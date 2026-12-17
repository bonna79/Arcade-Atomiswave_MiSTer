// aica_top.sv: the AICA for the 2D core, after Flycast's aica_if.cpp, aica_mem.cpp, aica.cpp, sgc_if.cpp and arm_mem.cpp:
// the sound CPU (aica_arm.sv), the voices (aica_voices.sv), the timers and interrupts (aica_intc.sv), the register file
// both CPUs share, the RTC, and sound RAM in DDR3. No DSP yet: its registers read 0 and the voices run as Flycast does
// with its DSP off (a voice sending only to the DSP is heard at its DSP level / 16).
//
// Registers (16 bits in the low half of each longword; the SH-4 at 0x00700000, aw_bus dev 4; the ARM at 0x800000):
//   0x0000-0x1FFF  the 64 voices' registers (aica_voices)
//   0x2000-0x27FF  stored (the DSP's output levels and pans)
//   0x2800         MVOL [3:0], VER, DAC18B, MEM8MB, Mono [15] (stored; MVOL, DAC18B and Mono used by the mix)
//   0x2808         MIDI: no input, output always empty (MIEMP, MOEMP set: Flycast's ReadCommonReg)
//   0x280C         MOBUF, MSLC [13:8]: the voice the monitor shows
//   0x2810, 0x2814 the monitor: EG, SGC, LP (LP cleared when read) and CA of voice MSLC
//   0x2890-0x28BC, 0x2D00, 0x2D04   timers and interrupts (aica_intc)
//   0x2C00         ARMRST [0] (the ARM held in reset while set), VREG [15:8]
//   0x3000-0x7FFF  the DSP: writes ignored, reads 0
// A 32-bit write writes the low half; the upper half of each longword holds nothing. Accesses from the two CPUs take
// turns, one at a time.
// The RTC (0x00710000, aw_bus dev 5): seconds, high half at +0, low half at +4, the write enable at +8 (a write to +0 or
// +4 needs it and clears it); it counts from RTC_INIT (seconds since 1950).
//
// Sound RAM: 2 MB (mirrored over the ARM's 8 MB) at SND_BASE in DDR3. The voices' wave reads go through aica_wcache
// (8 KB of lines read ahead of them, several reads in flight), the ARM's accesses one at a time through the engine
// here, the wave cache's reads first on the port. The ARM's instruction fetches go through a 2 KB direct-mapped cache
// of 32-byte lines, emptied while ARMRST is set (the SH-4 loads the driver then); an ARM store to a cached line drops
// it. Its data reads go through a 64-word cache that any write to sound RAM keeps current (as the wave cache is).
`default_nettype none
module aica_top
	import aw_pkg::*;
#(
	parameter int CLK_HZ = 81_000_000,
	parameter logic [31:0] RTC_INIT = 32'h8EF4_5680        // 2026-01-01 00:00:00
) (
	input  logic        clk,
	input  logic        rst,

	// the SH-4's side (aw_bus dev 4, dev 5)
	input  logic        r_req,
	input  logic        r_we,
	input  logic [14:0] r_addr,
	input  logic [31:0] r_wdata,
	input  logic [3:0]  r_be,
	output logic        r_ack,
	output logic [31:0] r_rdata,
	input  logic        t_req,          // the RTC
	input  logic        t_we,
	input  logic [3:0]  t_addr,
	input  logic [31:0] t_wdata,
	output logic        t_ack,
	output logic [31:0] t_rdata,

	output logic        sh4_irq,        // Holly's ISTEXT bit 1
	output logic signed [15:0] audio_l,
	output logic signed [15:0] audio_r,
	output logic        audio_tick,     // a new sample (44.1 kHz)
	input  logic        snd_wr,         // a write beat DDR3 took in sound RAM (anyone's), at 64-bit word snd_wr_word
	input  logic [17:0] snd_wr_word,
	output logic [3:0]  dbg_snd,        // a debug build's counters: the sample clock's tick, a pass of the voices done,
	                                    // an ARM memory access done, a clock the ARM waits for one

	output logic        m_rd,
	output logic        m_we,
	output logic [25:0] m_addr,
	output logic [7:0]  m_burst,
	output logic [63:0] m_wdata,
	output logic [7:0]  m_be,
	input  logic        m_busy,
	input  logic        m_rvalid,
	input  logic [63:0] m_rdata,
`ifdef AW_SND_SDRAM
	// sound RAM in the SDRAM module (aica_sdram.sv): the voices' port and the ARM's there; the DDR3 port is not used
	output logic        s_vreq,
	output logic [20:0] s_vaddr,
	output logic        s_vbyte,
	input  logic        s_vack,
	input  logic [15:0] s_vdata,
	output logic        s_areq,
	output logic        s_awe,
	output logic        s_an4,
	output logic [20:2] s_aaddr,
	output logic [31:0] s_awdata,
	output logic [3:0]  s_abe,
	input  logic        s_aack,
	input  logic [63:0] s_ardata,
`endif

	output logic [63:0] dbg
);
	// ---------------------------------------------------------------- the sample clock
	// 44,100 ticks in CLK_HZ clocks, counted in units of a common divisor of the two (2026-12-17, room: at 81 MHz 900,
	// a step of 49 in 90,000, 17 bits instead of 32 for the same ticks)
	localparam int SG = (CLK_HZ % 900 == 0) ? 900 : 1;
	localparam int SSTEP = 44100 / SG, SMOD = CLK_HZ / SG, SW = $clog2(SMOD + SSTEP);
	logic [SW-1:0] sacc;
	logic        sample;
	always_ff @(posedge clk)
	begin
		sample <= 1'b0;
		if (sacc + SW'(SSTEP) >= SW'(SMOD)) begin sacc <= sacc + SW'(SSTEP) - SW'(SMOD); sample <= 1'b1; end
		else sacc <= sacc + SW'(SSTEP);
		if (rst) begin sacc <= '0; sample <= 1'b0; end
	end

	// ---------------------------------------------------------------- the ARM
	logic        armrst;
	logic [7:0]  vreg;
	logic        a_req, a_we, a_byte, a_fetch, a_ack;
	logic [23:0] a_addr;
	logic [31:0] a_wdata, a_rdata;
	logic        fiq;
	aica_arm u_arm (.clk, .rst(rst || armrst), .ce(1'b1), .fiq, .mem_req(a_req), .mem_we(a_we), .mem_byte(a_byte),
		.mem_fetch(a_fetch), .mem_addr(a_addr), .mem_wdata(a_wdata), .mem_ack(a_ack), .mem_rdata(a_rdata));

	// ---------------------------------------------------------------- the register file
	// one access at a time: {16-bit register byte address, write, byte enables, data}
	logic        g_go, g_we, g_arm;
	logic [14:0] g_a;                   // byte address of the 16-bit register
	logic [1:0]  g_be;
	logic [15:0] g_wd;
	logic [15:0] g_rd;
	logic        g_busy;

	// voices
	logic        v_we, v_done, lp_clr;
	logic [12:0] v_waddr;
	logic [15:0] v_rdata;
	logic signed [31:0] mixl, mixr;
	logic signed [31:0] mixs [0:15];
	logic [5:0]  mslc;
	logic [12:0] mon_eg;
	logic [1:0]  mon_sgc;
	logic        mon_lp;
	logic [15:0] mon_ca;
	logic        w_req, w_byte, w_ack;
	logic [20:0] w_addr;
	logic [15:0] w_data;
	aica_voices u_voices (.clk, .rst, .we(v_we), .waddr(g_a[12:0]), .wbe(g_be), .wdata(g_wd), .raddr(g_a[12:0]),
		.rdata(v_rdata), .sample, .dsp_on(1'b0), .done(v_done), .mixl, .mixr, .mixs,
		.mslc, .lp_clr, .mon_eg, .mon_sgc, .mon_lp, .mon_ca,
		.rd_req(w_req), .rd_addr(w_addr), .rd_byte(w_byte), .rd_ack(w_ack), .rd_data(w_data));
	// timers and interrupts
	logic        i_we;
	logic [15:0] i_rdata;
	aica_intc u_intc (.clk, .rst, .sample, .dma_end(1'b0), .we(i_we), .wbe(g_be), .addr({1'b0, g_a}), .wdata(g_wd),
		.rdata(i_rdata), .fiq, .sh4_irq);
	// stored: 0x2000-0x2FFF
	logic [15:0] st_q;
	logic [15:0] common0, common8;      // 0x2800, 0x280C
	bram_be #(.W(16), .D(2048)) u_st (.clk, .we(gph == 2'd2 && g_we && g_a >= 15'h2000 && g_a < 15'h3000), .wa(g_a[11:1]),
		.be(g_be), .wd(g_wd), .ra(g_a[11:1]), .rq(st_q));

	wire g_voice = g_a < 15'h2000;
	wire g_intc = (g_a >= 15'h2890 && g_a <= 15'h28BC) || g_a == 15'h2D00 || g_a == 15'h2D04;
	assign v_we = g_go && g_we && g_voice;
	assign i_we = g_go && g_we && g_intc;
	assign mslc = common8[13:8];

	// the requests: the SH-4's (a strobe, kept until served) and the ARM's (held until acked)
	logic        sh_p;                  // an SH-4 access waits
	logic [1:0]  gph;                   // 0 idle, 1 read stage, 2 answer
	logic        arm_reg;               // the ARM's access is a register one
	assign arm_reg = a_addr[23];
	logic        a_rack;                // the ARM's register access answered
	always_ff @(posedge clk)
	begin
		r_ack <= 1'b0;
		a_rack <= 1'b0;
		lp_clr <= 1'b0;
		g_go <= 1'b0;
		if (r_req) sh_p <= 1'b1;
		case (gph)
			2'd0:
				if (sh_p || r_req)
				begin
					sh_p <= 1'b0;
					g_arm <= 1'b0;
					g_a <= {r_addr[14:2], 2'b00};
					g_we <= r_we && (r_be[1:0] != 2'b00);
					g_be <= r_we ? r_be[1:0] : 2'b11;
					g_wd <= r_wdata[15:0];
					g_go <= 1'b1;
					gph <= 2'd1;
				end
				else if (a_req && arm_reg && !a_rack && !a_ack)
				begin
					g_arm <= 1'b1;
					g_a <= {a_addr[14:2], 2'b00};
					if (a_byte)
					begin
						g_we <= a_we && !a_addr[1];
						g_be <= a_addr[0] ? 2'b10 : 2'b01;
						g_wd <= {a_wdata[7:0], a_wdata[7:0]};
					end
					else
					begin
						g_we <= a_we;
						g_be <= 2'b11;
						g_wd <= a_wdata[15:0];
					end
					g_go <= 1'b1;
					gph <= 2'd1;
				end
			2'd1: gph <= 2'd2;                  // the stored register's read (st_q) settles
			2'd2:
			begin
				logic [15:0] v;
				if (g_voice) v = v_rdata;
				else if (g_intc) v = i_rdata;
				else if (g_a == 15'h2800) v = common0;
				else if (g_a == 15'h2808) v = 16'h0900;              // MIEMP, MOEMP
				else if (g_a == 15'h280C) v = common8;
				else if (g_a == 15'h2810) v = {mon_lp, mon_sgc, mon_eg};
				else if (g_a == 15'h2814) v = mon_ca;
				else if (g_a == 15'h2C00) v = {vreg, 7'd0, armrst};
				else if (g_a < 15'h3000) v = st_q;
				else v = 16'h0000;
				g_rd <= v;
				if (!g_we && g_a == 15'h2810 && g_be[1]) lp_clr <= 1'b1;   // LP read: cleared
				if (g_we)
				begin
					if (g_a == 15'h2800) begin if (g_be[0]) common0[7:0] <= g_wd[7:0]; if (g_be[1]) common0[15:8] <= g_wd[15:8]; end
					if (g_a == 15'h280C) begin if (g_be[0]) common8[7:0] <= g_wd[7:0]; if (g_be[1]) common8[15:8] <= g_wd[15:8]; end
					if (g_a == 15'h2C00 && !g_arm)
					begin
						if (g_be[0]) armrst <= g_wd[0];
						if (g_be[1]) vreg <= g_wd[15:8];
					end
				end
				if (g_arm) a_rack <= 1'b1;
				else begin r_ack <= 1'b1; r_rdata <= {16'd0, v}; end
				gph <= 2'd0;
			end
			default: gph <= 2'd0;
		endcase
		if (rst)
		begin
			gph <= 2'd0; sh_p <= 1'b0; armrst <= 1'b1; vreg <= '0; common0 <= '0; common8 <= '0;
		end
	end

	// ---------------------------------------------------------------- the RTC
	localparam int RW = $clog2(CLK_HZ);    // (2026-12-17, room: the clocks of a second in 27 bits at 81 MHz, not 32)
	logic [31:0] rtc;
	logic [RW-1:0] rsec;
	logic        rtc_en;
	always_ff @(posedge clk)
	begin
		t_ack <= 1'b0;
		if (rsec == RW'(CLK_HZ - 1)) begin rsec <= '0; rtc <= rtc + 32'd1; end
		else rsec <= rsec + 1'b1;
		if (t_req)
		begin
			t_ack <= 1'b1;
			if (t_we)
				case (t_addr[3:2])
					2'd0: if (rtc_en) begin rtc[31:16] <= t_wdata[15:0]; rtc_en <= 1'b0; end
					2'd1: if (rtc_en) begin rtc[15:0] <= t_wdata[15:0]; rtc_en <= 1'b0; end
					2'd2: rtc_en <= t_wdata[0];
					default: ;
				endcase
			else
				case (t_addr[3:2])
					2'd0: t_rdata <= {16'd0, rtc[31:16]};
					2'd1: t_rdata <= {16'd0, rtc[15:0]};
					2'd2: t_rdata <= {31'd0, rtc_en};
					default: t_rdata <= '0;
				endcase
		end
		if (rst) begin rtc <= RTC_INIT; rsec <= '0; rtc_en <= 1'b0; end
	end

`ifdef AW_SND_SDRAM
	// ---------------------------------------------------------------- sound RAM in SDRAM: the voices, the ARM
	// The voices read the chip itself (aica_sdram.sv: a word is in 6 clocks after its access starts, and theirs start
	// first). So does the ARM, but for its instruction fetches, which keep their 2 KB direct-mapped cache of 32-byte
	// lines (a line is four 64-bit reads), emptied while ARMRST is set (the SH-4 loads the driver then); an ARM store
	// to a cached line drops it. No wave cache and no data cache: nothing is queued behind the renderer here.
	assign m_rd = 1'b0;
	assign m_we = 1'b0;
	assign m_addr = '0;
	assign m_burst = 8'd1;
	assign m_wdata = '0;
	assign m_be = '0;
	assign s_vreq = w_req;
	assign s_vaddr = w_addr;
	assign s_vbyte = w_byte;
	assign w_ack = s_vack;
	assign w_data = s_vdata;
	(* ramstyle = "M10K, no_rw_check" *) logic [63:0] ic_d [0:255];   // a 64-bit beat an entry
	(* ramstyle = "MLAB, no_rw_check" *) logic [9:0] ic_tag [0:63];   // address bits 20:11
	logic [63:0] ic_v;
	logic [63:0] ic_q;
	wire  [5:0]  a_line = a_addr[10:5];
	wire  [7:0]  a_beat = a_addr[10:3];
	wire  [9:0]  ic_tq = ic_tag[a_line];
	typedef enum logic [3:0] { M_IDLE, M_HIT, M_ARD, M_AWR, M_FILL } mst_t;
	mst_t ms;
	logic [1:0]  fb;                    // fill beats in
	logic [7:0]  ic_wa;
	logic [63:0] ic_wd;
	logic        ic_we;
	logic [31:0] arm_rd;
	logic        arm_mack;              // the ARM's memory access answered
	always_ff @(posedge clk)
	begin
		ic_q <= ic_d[ic_we ? ic_wa : a_beat];
		if (ic_we) ic_d[ic_wa] <= ic_wd;
	end
	always_ff @(posedge clk)
		if (ms == M_FILL && s_aack && fb == 2'd3) ic_tag[a_line] <= a_addr[20:11];
	always_comb
	begin
		s_areq = 1'b0; s_awe = 1'b0; s_an4 = 1'b0; s_aaddr = a_addr[20:2]; s_awdata = a_wdata; s_abe = 4'hF;
		case (ms)
			M_ARD: s_areq = 1'b1;
			M_AWR:
			begin
				s_areq = 1'b1; s_awe = 1'b1;
				if (a_byte) s_abe = 4'd1 << a_addr[1:0];
			end
			M_FILL: begin s_areq = 1'b1; s_an4 = 1'b1; s_aaddr = {a_addr[20:5], fb, 1'b0}; end
			default: ;
		endcase
	end
	always_ff @(posedge clk)
	begin
		arm_mack <= 1'b0;
		ic_we <= 1'b0;
		case (ms)
			M_IDLE:
				if (a_req && !arm_reg && !a_ack && !arm_mack)
				begin
					if (a_fetch) ms <= M_HIT;
					else if (a_we) ms <= M_AWR;
					else ms <= M_ARD;
				end
			M_HIT:                                       // ic_q holds the word now
				if (ic_v[a_line] && ic_tq == a_addr[20:11])
				begin
					arm_rd <= a_addr[2] ? ic_q[63:32] : ic_q[31:0]; arm_mack <= 1'b1; ms <= M_IDLE;
				end
				else begin fb <= 2'd0; ms <= M_FILL; end
			M_ARD:
				if (s_aack) begin arm_rd <= s_ardata[31:0]; arm_mack <= 1'b1; ms <= M_IDLE; end
			M_AWR:                                       // (answered as the write's access starts)
				if (s_aack)
				begin
					if (ic_tq == a_addr[20:11]) ic_v[a_line] <= 1'b0;
					arm_mack <= 1'b1;
					ms <= M_IDLE;
				end
			M_FILL:
				if (s_aack)
				begin
					ic_we <= 1'b1; ic_wa <= {a_line, fb}; ic_wd <= s_ardata;
					if (fb == a_addr[4:3]) arm_rd <= a_addr[2] ? s_ardata[63:32] : s_ardata[31:0];
					fb <= fb + 2'd1;
					if (fb == 2'd3)
					begin
						ic_v[a_line] <= 1'b1;
						arm_mack <= 1'b1;
						ms <= M_IDLE;
					end
				end
			default: ms <= M_IDLE;
		endcase
		if (armrst) ic_v <= '0;
		if (rst) begin ms <= M_IDLE; ic_v <= '0; end
	end
`else
	// ---------------------------------------------------------------- sound RAM: the voices, the ARM and its caches
	// The voices' wave reads go through aica_wcache (a cache of its own that reads ahead of them), the ARM's through the
	// engine below. They share the AICA's DDR3 port: the wave cache's reads first, the engine's accesses when it has
	// none, and each read's beats back to whoever made it (m_rvalid's beats come in the order the reads were taken).
	logic        wc_rd, e_rd, e_we, e_busy, e_rvalid, wc_rvalid;
	logic [25:0] wc_addr, e_addr;
	logic [7:0]  wc_burst, e_burst, e_be;
	logic [63:0] e_wdata;
	logic [1:0]  wc_dbg;
	aica_wcache #(.SND_BASE(SND_BASE)) u_wcache (.clk, .rst, .w_req, .w_addr, .w_byte, .w_ack, .w_data, .snd_wr,
		.snd_wr_word, .m_rd(wc_rd), .m_addr(wc_addr), .m_burst(wc_burst), .m_busy, .m_rvalid(wc_rvalid), .m_rdata, .dbg(wc_dbg));
	assign m_rd = wc_rd || e_rd;
	assign m_we = !wc_rd && e_we;
	assign m_addr = wc_rd ? wc_addr : e_addr;
	assign m_burst = wc_rd ? wc_burst : e_burst;
	assign m_wdata = e_wdata;
	assign m_be = e_be;
	assign e_busy = m_busy || wc_rd;
	// the reads taken, oldest first: who made each (1: the wave cache) and its beats less one (at most 8)
	logic [7:0]  rr_w;
	logic [23:0] rr_l;
	logic [3:0]  rr_n;
	logic [2:0]  rr_b;                      // the oldest one's beats in
	assign wc_rvalid = m_rvalid && rr_w[0];
	assign e_rvalid = m_rvalid && !rr_w[0];
	always_ff @(posedge clk)
	begin
		logic [7:0]  w;
		logic [23:0] l;
		logic [3:0]  n;
		w = rr_w; l = rr_l; n = rr_n;
		if (m_rvalid)
		begin
			if (rr_b == l[2:0]) begin w = {1'b0, w[7:1]}; l = {3'd0, l[23:3]}; n = n - 4'd1; rr_b <= 3'd0; end
			else rr_b <= rr_b + 3'd1;
		end
		if (m_rd && !m_busy)
		begin
			w[n[2:0]] = wc_rd; l[3 * n[2:0] +: 3] = 3'((wc_rd ? wc_burst : e_burst) - 8'd1);
			n = n + 4'd1;
		end
		rr_w <= w; rr_l <= l; rr_n <= n;
		if (rst) begin rr_n <= '0; rr_b <= '0; end
	end

	(* ramstyle = "M10K, no_rw_check" *) logic [63:0] ic_d [0:255];   // a 64-bit beat an entry
	logic [9:0]  ic_tag [0:63];         // address bits 20:11
	logic [63:0] ic_v;
	logic [63:0] ic_q;
	wire  [5:0]  a_line = a_addr[10:5];
	wire  [7:0]  a_beat = a_addr[10:3];
	typedef enum logic [3:0] { M_IDLE, M_HIT, M_ARD, M_ARDW, M_AWR, M_FILL, M_FILLW, M_DC } mst_t;
	// The ARM's data reads go through a cache of 64 DDR3 words kept the same way (a write to sound RAM by anyone
	// empties the word's entry, one during the read that would fill it keeps it empty, and the ARM's own write empties it
	// at once): its sound driver polls its command queues in sound RAM most of the time, and every read was a DDR3 round
	// trip queued behind the renderer's bursts (the owner hears the sound cut out and distort in the 3D games' heavy
	// scenes, where the voices never miss a sample).
	// (64 entries: the driver's busy words are few, and each entry's valid flag costs logic, 256 of them some 500 ALMs)
	(* ramstyle = "M10K, no_rw_check" *) logic [75:0] dc_m [0:63];   // {address bits 20:9, the word}
	logic [75:0] dc_q;
	logic [63:0] dc_v;
	logic        dc_taint;
	mst_t ms;
	always_ff @(posedge clk)
	begin
		if (ms == M_ARDW && e_rvalid) dc_m[a_addr[8:3]] <= {a_addr[20:9], m_rdata};
		dc_q <= dc_m[a_addr[8:3]];
	end
	logic [1:0]  fb;                    // fill beats in
	logic [7:0]  ic_wa;
	logic [63:0] ic_wd;
	logic        ic_we;
	logic        fetch_ack;             // a fetch answered from the cache
	logic [31:0] arm_rd;
	logic        arm_mack;              // the ARM's memory access answered

	always_ff @(posedge clk)
	begin
		ic_q <= ic_d[ic_we ? ic_wa : a_beat];
		if (ic_we) ic_d[ic_wa] <= ic_wd;
	end

	always_comb
	begin
		e_rd = 1'b0; e_we = 1'b0; e_burst = 8'd1; e_wdata = {a_wdata, a_wdata}; e_be = 8'h00;
		e_addr = SND_BASE + {8'd0, a_addr[20:3]};
		case (ms)
			M_ARD: e_rd = 1'b1;
			M_AWR:
			begin
				e_we = 1'b1;
				if (a_byte) e_be = 8'd1 << a_addr[2:0];
				else e_be = a_addr[2] ? 8'hF0 : 8'h0F;
			end
			M_FILL: begin e_rd = 1'b1; e_burst = 8'd4; e_addr = SND_BASE + {8'd0, a_addr[20:5], 2'd0}; end
			default: ;
		endcase
	end

	always_ff @(posedge clk)
	begin
		arm_mack <= 1'b0;
		ic_we <= 1'b0;
		if (snd_wr && (ms == M_ARD || ms == M_ARDW) && snd_wr_word[5:0] == a_addr[8:3]) dc_taint <= 1'b1;
		case (ms)
			M_IDLE:
				if (a_req && !arm_reg && !a_ack && !arm_mack)
				begin
					if (a_fetch) ms <= M_HIT;
					else if (a_we) ms <= M_AWR;
					else ms <= M_DC;
				end
			M_HIT:                                       // ic_q holds the word now
				if (ic_v[a_line] && ic_tag[a_line] == a_addr[20:11])
				begin
					arm_rd <= a_addr[2] ? ic_q[63:32] : ic_q[31:0]; arm_mack <= 1'b1; ms <= M_IDLE;
				end
				else ms <= M_FILL;
			M_DC:                                        // dc_q holds the entry of the word now
				if (dc_v[a_addr[8:3]] && dc_q[75:64] == a_addr[20:9])
				begin
					arm_rd <= a_addr[2] ? dc_q[63:32] : dc_q[31:0]; arm_mack <= 1'b1; ms <= M_IDLE;
				end
				else begin dc_taint <= 1'b0; ms <= M_ARD; end
			M_ARD: if (!e_busy) ms <= M_ARDW;
			M_ARDW:
				if (e_rvalid)
				begin
					arm_rd <= a_addr[2] ? m_rdata[63:32] : m_rdata[31:0];
					arm_mack <= 1'b1;
					dc_v[a_addr[8:3]] <= !dc_taint && !(snd_wr && snd_wr_word[5:0] == a_addr[8:3]);
					ms <= M_IDLE;
				end
			M_AWR:
				if (!e_busy)
				begin
					if (ic_tag[a_line] == a_addr[20:11]) ic_v[a_line] <= 1'b0;
					dc_v[a_addr[8:3]] <= 1'b0;
					arm_mack <= 1'b1;
					ms <= M_IDLE;
				end
			M_FILL: if (!e_busy) begin fb <= 2'd0; ms <= M_FILLW; end
			M_FILLW:
				if (e_rvalid)
				begin
					// a beat a clock, as they come
					ic_we <= 1'b1; ic_wa <= {a_line, fb}; ic_wd <= m_rdata;
					if (fb == a_addr[4:3]) arm_rd <= a_addr[2] ? m_rdata[63:32] : m_rdata[31:0];
					fb <= fb + 2'd1;
					if (fb == 2'd3)
					begin
						ic_v[a_line] <= 1'b1; ic_tag[a_line] <= a_addr[20:11];
						arm_mack <= 1'b1;
						ms <= M_IDLE;
					end
				end
			default: ms <= M_IDLE;
		endcase
		if (armrst) ic_v <= '0;
		if (snd_wr) dc_v[snd_wr_word[5:0]] <= 1'b0;
		if (rst) begin ms <= M_IDLE; ic_v <= '0; dc_v <= '0; end
	end
`endif
	assign a_ack = arm_mack || a_rack;
	assign a_rdata = a_rack ? {16'd0, g_rd} : arm_rd;

	// ---------------------------------------------------------------- the mix (Flycast's AICA_Sample, no DSP)
	function automatic logic signed [15:0] vol(input logic [3:0] m);
		case (m)
			4'd0: return 16'sd0; 4'd1: return 16'sd256; 4'd2: return 16'sd362; 4'd3: return 16'sd512; 4'd4: return 16'sd724;
			4'd5: return 16'sd1024; 4'd6: return 16'sd1448; 4'd7: return 16'sd2048; 4'd8: return 16'sd2896;
			4'd9: return 16'sd4096; 4'd10: return 16'sd5792; 4'd11: return 16'sd8192; 4'd12: return 16'sd11585;
			4'd13: return 16'sd16384; 4'd14: return 16'sd23170; default: return 16'sd32767;
		endcase
	endfunction
	// in three clocks (81 MHz): the mono mix, the master volume's products, the shift and clamp. The output is the mix
	// at an eighth (-18 dB) of Flycast's level before the clamp. At Flycast's level the games' loudest scenes go far past
	// full scale, and at -6 dB still (Flycast's voices through this stage: Demolish Fist's attract up to 3.5 times full
	// scale, 56,600 clipped samples in three minutes; The Rumble Fish 2.1 times; on the owner's Aero City the audio
	// build's recording of The Rumble Fish 2's demo fight 5,446 clipped samples, the hits heard distorted). At -18 dB the
	// largest of eight games' traces reach 0.88 (Demolish Fist), and the owner chose it by ear over -12 dB with a
	// limiter (2026-12-04). The games' music goes mostly through the DSP (sends 11 to 21 dB above the direct mix in
	// Demolish Fist's and The Rumble Fish's intro songs), which is missing here: with it the output gets louder again
	// (2026-12-17, room: the mix in 22 bits, as aica_voices sums it: 64 voices of -32768 .. 32767; the products in 38,
	// 22 x 18 bits, one DSP block each instead of two and an adder in logic for 32 x 18)
	logic signed [21:0] ml, mr;
	logic signed [37:0] pl, pr;
	logic [2:0] mph;
	always_ff @(posedge clk)
	begin
		audio_tick <= 1'b0;
		mph <= {mph[1:0], v_done};
		if (v_done)
		begin
			logic signed [21:0] xl, xr;
			logic signed [22:0] xm;
			xl = mixl[21:0]; xr = mixr[21:0];
			xm = 23'(xl) + 23'(xr);
			if (common0[15]) begin ml <= 22'(xm >>> 1); mr <= 22'(xm >>> 1); end
			else begin ml <= xl; mr <= xr; end
		end
		if (mph[0])
		begin
			logic signed [17:0] mv;
			mv = (common0[3:0] == 4'd15) ? 18'sd32768 : 18'(vol(common0[3:0]));
			pl <= 38'(ml) * 38'(mv);
			pr <= 38'(mr) * 38'(mv);
		end
		if (mph[1])
		begin
			logic signed [31:0] l, r;
			l = 32'(pl >>> 18); r = 32'(pr >>> 18);    // (>>> 15, then -18 dB)
			if (common0[8]) begin l = l >>> 2; r = r >>> 2; end
			audio_l <= (l > 32'sd32767) ? 16'sd32767 : (l < -32'sd32768) ? -16'sd32768 : 16'(l);
			audio_r <= (r > 32'sd32767) ? 16'sd32767 : (r < -32'sd32768) ? -16'sd32768 : 16'(r);
			audio_tick <= 1'b1;
		end
		if (rst) begin audio_l <= '0; audio_r <= '0; mph <= '0; end
	end

	assign dbg_snd = {a_req && !a_ack, a_req && a_ack, v_done, sample};
	assign dbg = {armrst, 3'd0, ms, gph, 2'd0, a_req, a_fetch, a_ack, fiq, sh4_irq, 3'd0, a_addr, 16'd0};
endmodule
`default_nettype wire
