// DDR3 arbiter (gaelco3d-mister's g3d_ddrarb.sv, the same owner, made for N masters): N Avalon masters (64-bit beats, the core's 256 MB window at byte 0x30000000) onto the framework's port, fixed
// priority (master 0 first: the scan-out). Reads are pipelined: a read command is taken while earlier reads' data are still
// coming back (up to 8 outstanding); a FIFO of (master, beats) routes the returning beats. A write burst waits until no read is
// outstanding and then has the port to itself. A master that is not being served sees `busy`.
// A master held in reset (`flush`) may leave a write burst unfinished: the arbiter then ends it itself with beats that write
// nothing, so the port is never left waiting. `quiet` says a master has nothing in flight (no burst, no read data to come):
// its reset should last until then, so no stale read data reaches it afterwards.
// The port's inputs come from a command register, loaded when it is empty or the port takes what it holds: the choice of
// master straight into the HPS's port missed 96 MHz (-0.73 ns, 20261030), and the port then took a command other than the
// one booked: a master left waiting for read data forever (Surf Planet's scan-out), or reads booked as outstanding with
// none (writes held off for good). Behind it a skid register: a command is accepted while the skid is empty, so the port's
// busy goes only to the two registers' enables, not through the choice of master into the masters (-0.66 ns, 20261031b).
// The write data and byte enables follow the write's master alone (not the read-or-write choice), and the read data come
// a clock after the port gives them (straight into the masters' RAMs they missed 96 MHz).
`default_nettype none
module aw2d_ddrarb #(
	parameter int N = 5,
	parameter int AW = 25,                   // master address width (64-bit words)
	parameter logic [28:0] BASE = 29'h600_0000, // the window's first word on the port (byte 0x30000000)
	parameter logic [N-1:0] URGW = '0           // masters whose waiting write stops new reads at once (not after 32 clocks)
) (
	input  logic        clk,
	input  logic        rst,

	input  logic [N-1:0]       wovr,             // masters whose write goes while reads are outstanding (below; static)
	input  logic [N-1:0]       rdhi,             // masters whose read goes ahead of all but masters 0 to 2's (below; static)
	input  logic [N-1:0]       flush,
	output logic [N-1:0]       quiet,
	input  logic [N-1:0]       m_rd,
	input  logic [N-1:0]       m_we,
	input  logic [N-1:0][AW-1:0] m_addr,
	input  logic [N-1:0][7:0]  m_burst,
	input  logic [N-1:0][63:0] m_wdata,
	input  logic [N-1:0][7:0]  m_be,
	output logic [N-1:0]       m_busy,
	output logic [N-1:0]       m_rvalid,
	output logic [63:0]      m_rdata,

	input  logic        ddr_busy,
	output logic [7:0]  ddr_burst,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we,
	output logic        w_take,         // a write beat taken this clock (a flushed master's too) ...
	output logic [N-1:0] w_own,         // ... and its master, one-hot, from registers (valid with w_take): for followers of
	                                    // the port's writes, without every master's request through the choice into busy
	output logic [15:0] dbg             // the diagnostic overlay: busy, reads outstanding / full, a write burst and its owner,
	                                    // a write starved, a write offered, the read FIFO's pointers
);
	// outstanding reads
	(* ramstyle = "logic" *) logic [N-1:0] of_own [0:7];   // one-hot, in registers: the returning beat's owner a bit
	logic       of_ne;                  // reads outstanding (a register)
	logic [7:0] of_n   [0:7];
	logic [3:0] of_wp, of_rp;
	logic [7:0] rcnt;                       // beats of the head entry received
	logic [N-1:0] h_own;                      // of_own[of_rp] in a register: the 8-way choice ahead of the masters' read
	                                        // enables (of_ne -> the band RAMs' write enables -0.72 ns, 20261101)
	logic       of_empty, of_full;      // of_full a register (as of_ne): the pointers' compare was a 96 MHz path into m_busy
	assign of_empty = (of_wp == of_rp);

	typedef enum logic { A_IDLE, A_WR } ast_t;
	ast_t       ast;
	localparam int MW = (N > 1) ? $clog2(N) : 1;
	logic [MW-1:0] own, sel;
	logic [7:0] wcnt;
	logic       any_rd, any_we;
	logic [MW-1:0] rsel, wsel;
	logic [N-1:0] rd_oh;                  // the read chosen, one-hot (2026-12-21: the masters' busy from it, below)
	logic       go_rd;                    // a read may go this clock, from registers alone (which one apart)
	logic [MW-1:0] wsel_r;                // the write's master chosen a clock ahead (a master asking stays asking until it
	                                      // is served): the masters' requests went through the choice into the 64-bit data
	                                      // mux and missed 81 MHz (-0.29 ns, 20261125)
	always_ff @(posedge clk) wsel_r <= wsel;

	// The read chosen, one-hot, in two chains of ANDs (the lowest master asking; with rdhi, the lowest of masters 3 up
	// with rdhi asking while none of 0 to 2 is), and the binary choice encoded from it. The busy of each master comes
	// from its own bit: before, every master's request went through the choice (a chain over all N requests), into a
	// binary select and its decode, into the busy of all (the tile core's texture request flag took the G2 DMA's
	// and the frame copy's state through it: -0.13 to -0.31 ns at 81 MHz in 6 seeds of 13, 2026-12-21). A read-only
	// master's busy now depends on the requests of the masters ahead of it, a rdhi master's, and registers. The same
	// choice as before, clock for clock.
	always_comb
	begin
		logic taken, htaken, lo;
		logic [N-1:0] pri, hi;
		any_rd = 1'b0;
		any_we = 1'b0; wsel = '0;
		for (int i = N - 1; i >= 0; i--)
		begin
			if (m_rd[i]) any_rd = 1'b1;
			if (m_we[i]) begin any_we = 1'b1; wsel = MW'(i); end
		end
		// rdhi (2026-12-10): a read that goes ahead of the masters above 2. The order above is the tile core's and the
		// list builder's before the CH2 DMA's, and the tile core reads all but continuously while it draws (up to
		// eight reads in flight, and each one that returns is its next): the DMA's bursts got in only in the gaps,
		// 2 to 6 clocks a word on the board where its stream takes one, and Dolphin Blue and Demolish Fist wait in
		// a loop for the DMA's end (3 to 9% of their slow scenes' time, from the board's PC samples).
		taken = 1'b0; htaken = 1'b0; lo = 1'b0;
		pri = '0; hi = '0;
		for (int i = 0; i < N; i++)
		begin
			pri[i] = m_rd[i] && !taken;
			taken = taken || m_rd[i];
			if (i < 3) lo = lo || m_rd[i];
			if (i >= 3)
			begin
				hi[i] = m_rd[i] && rdhi[i] && !htaken;
				htaken = htaken || (m_rd[i] && rdhi[i]);
			end
		end
		rd_oh = (htaken && !lo) ? hi : pri;
		rsel = '0;
		for (int i = 0; i < N; i++) if (rd_oh[i]) rsel = rsel | MW'(i);
	end

	// the command register (the port's inputs)
	logic        o_rd, o_we;
	logic [AW-1:0] o_addr;
	logic [7:0]  o_burst, o_be;
	logic [63:0] o_din;
	logic        s_v, s_rd, s_we;       // the skid register
	logic [AW-1:0] s_addr;
	logic [7:0]  s_burst, s_be;
	logic [63:0] s_din;
	logic        free;                  // a command or a beat is accepted this clock (the skid is empty)
	logic        o_go;                  // the command register is empty or the port takes it this clock
	logic [AW-1:0] c_addr;              // the command chosen (2026-12-21, below): the one choice of master for the command
	logic [7:0]  c_burst;               // register, the skid, the read FIFO's beat count and the write burst's length alike
	logic [63:0] c_din;
	logic [N-1:0] b_more;               // per master: its burst is more than one beat (chosen by wsel_r a bit, not the burst)
	assign free = !s_v;
	assign o_go = !(o_rd || o_we) || !ddr_busy;
	logic [MW-1:0] wown;                  // the write's master (a burst's owner, else the one asking)
	logic        r_ready;               // the read data, registered
	logic [63:0] r_dout;
	always_ff @(posedge clk) begin r_ready <= ddr_dout_ready && !rst; r_dout <= ddr_dout; end

	// a read goes first if one is asked for and there is room; a write only with nothing outstanding. A write that has waited
	// 32 clocks stops new reads until the outstanding ones are back and it has gone (the rasterizer reads all but
	// continuously in a heavy frame: the display-list writer's writes waited, the TMS's render FIFO filled, the TMS stalled
	// and its frame ran past the vblank). do_wb: a later beat of a write burst (or one the arbiter makes for a flushed master)
	// URGW (2026-12-09): the CPU's writes. Its reads wait behind its posted writes (cpu_bridge keeps them in order), so a
	// write held 32 clocks behind the renderer's reads held the CPU too (a debug build counting the CPU bus's waits: the
	// slow 3D scenes 110k to 245k clocks a field for main RAM). uw: such a write asking, a clock late (from registers).
	// wovr (2026-12-10): a write that does not wait for the reads in flight (and stops new reads at once, as URGW's). The port takes commands in order and gives
	// each read's data as they were when it was taken, so only the wait is gone: it was the DDR3 read latency for every
	// burst of the display-list writer's while the tile core draws (a picture's lists took twice as long to build
	// then: tb_pvr -ahead, 585,000 clocks alone, 1,190,000 with a read latency of 30 clocks, 775,000 with 4).
	logic do_rd, do_wr, do_wb;
	logic [5:0] wwait;
	logic       uw;
	always_ff @(posedge clk)
	begin
		wwait <= (rst || do_wr || !any_we) ? 6'd0 : (wwait[5] ? wwait : wwait + 6'd1);
		uw <= !rst && |(m_we & (URGW | wovr));
	end
	always_comb
	begin
		go_rd = free && (ast == A_IDLE) && !of_full && !wwait[5];
		do_rd = go_rd && any_rd && (!uw || m_rd[0]);   // (the scan-out not held)
		do_wr = free && (ast == A_IDLE) && !do_rd && m_we[wsel_r] && (!of_ne || wovr[wsel_r]);
		do_wb = free && (ast == A_WR) && (m_we[own] || flush[own]);
		sel = do_rd ? rsel : (ast == A_WR) ? own : wsel_r;
		wown = (ast == A_WR) ? own : wsel_r;
		// One choice of master each for the address, the burst and the data (2026-12-21): the same muxes fed the
		// command register and the skid as one expression each, but the read FIFO's beat count had a mux of its own by
		// rsel and the write burst's length one by wsel_r (8 bits by 15 masters each, ~80 ALM together). While do_rd,
		// sel is rsel; while do_wr (ast idle, no read), sel is wsel_r: c_burst is the same value where those were used.
		// The burst's length compare stays on the registers' choice (wsel_r), a bit per master, off the sel path.
		c_addr = m_addr[sel]; c_burst = m_burst[sel]; c_din = m_wdata[wown];
		for (int i = 0; i < N; i++) b_more[i] = (m_burst[i] != 8'd1);

		ddr_rd = o_rd;
		ddr_we = o_we;
		ddr_addr = BASE | 29'(o_addr);
		ddr_burst = o_burst;
		ddr_din = o_din;
		ddr_be = o_be;
		// each master's busy from its own bit of the choice (above): a read goes to master i when i is the one chosen
		// and nothing holds reads; the uw hold spares the scan-out alone, and the choice of any other master says the
		// scan-out is not asking, so for them it is !uw. The write terms carry the master's own m_we beside the
		// chosen one's (the same signal when the master is the one chosen): a master that never writes (its m_we tied
		// low) then has no do_wr term at all, and no request of the others in its busy but the ones ahead of it (and
		// a rdhi master's, as its read goes ahead). The write-burst term is spelt out per master, not through do_wb:
		// when own is i, do_wb's m_we[own] || flush[own] is m_we[i] || flush[i], the same; but through do_wb every
		// master's m_we (a 15:1 mux) was in every flushed read-only master's busy, and the system clock's worst path
		// on seed 2 of 55bc5a3 went hold -> the loader's m_we -> that mux -> do_wb -> the texture unit's queue
		// (-0.79 ns). Now a read-only master's write-burst term is registers alone (free, ast, own, flush).
		for (int i = 0; i < N; i++)
			m_busy[i] = !((go_rd && rd_oh[i] && (i == 0 || !uw)) ||
			              (do_wr && wsel_r == MW'(i) && m_we[i]) ||
			              (free && (ast == A_WR) && own == MW'(i) && (m_we[i] || flush[i])));
		w_take = do_wr || do_wb;
		w_own = N'(1) << wown;

		m_rdata = r_dout;
		m_rvalid = (of_ne && r_ready) ? h_own : '0;
	end

	assign dbg = {ddr_busy, of_ne, of_full, ast == A_WR, 2'(own), wwait[5], do_wr, of_wp, of_rp};

	// what each master has in flight
	always_comb
	begin
		logic [3:0] cnt;
		cnt = of_wp - of_rp;
		for (int i = 0; i < N; i++)
			quiet[i] = !((ast == A_WR) && (own == MW'(i)));
		for (int k = 0; k < 8; k++)
			if ({1'b0, 3'(3'(k) - of_rp[2:0])} < cnt)
				quiet = quiet & ~of_own[k];
	end

	always_ff @(posedge clk)
	begin
		// the command register and the skid: the port takes them in order
		begin
			logic [7:0] c_be;
			c_be = (ast == A_WR && !m_we[own]) ? 8'h00 : m_be[wown];
			if (o_go)
			begin
				if (s_v)
				begin
					o_rd <= s_rd; o_we <= s_we; o_addr <= s_addr; o_burst <= s_burst; o_din <= s_din; o_be <= s_be;
					s_v <= 1'b0;
				end
				else
				begin
					o_rd <= do_rd; o_we <= do_wr || do_wb;
					o_addr <= c_addr; o_burst <= c_burst; o_din <= c_din; o_be <= c_be;
				end
			end
			else if (do_rd || do_wr || do_wb)
			begin
				s_v <= 1'b1;
				s_rd <= do_rd; s_we <= do_wr || do_wb;
				s_addr <= c_addr; s_burst <= c_burst; s_din <= c_din; s_be <= c_be;
			end
		end
		// read commands (booked as they go into the register: the port gives their data in order, after it takes them)
		if (do_rd)
		begin
			of_own[of_wp[2:0]] <= rd_oh;              // (= 1 << rsel: one-hot while do_rd)
			of_n[of_wp[2:0]] <= c_burst;              // (= m_burst[rsel] while do_rd)
			of_wp <= of_wp + 4'd1;
		end
		// read data
		if (r_ready && of_ne)
		begin
			if (rcnt + 8'd1 == of_n[of_rp[2:0]])
			begin
				rcnt <= 8'd0;
				of_rp <= of_rp + 4'd1;
			end
			else
				rcnt <= rcnt + 8'd1;
		end
		// write bursts: wcnt is one more than the beats left (the burst's length as chosen, straight from the shared mux
		// into the register: no subtraction behind the choice of master), so the last beat goes at 2
		case (ast)
			A_IDLE:
				if (do_wr && b_more[wsel_r])
				begin
					own <= wsel_r;
					wcnt <= c_burst;                   // (= m_burst[wsel_r] while do_wr)
					ast <= A_WR;
				end
			A_WR:
				if (do_wb)
				begin
					wcnt <= wcnt - 8'd1;
					if (wcnt == 8'd2)
						ast <= A_IDLE;
				end
			default: ast <= A_IDLE;
		endcase
		// outstanding after this clock
		begin
			logic [3:0] wp_n, rp_n;
			wp_n = of_wp + 4'(do_rd);
			rp_n = of_rp + 4'(r_ready && of_ne && (rcnt + 8'd1 == of_n[of_rp[2:0]]));
			of_ne <= (wp_n != rp_n);
			of_full <= (wp_n[2:0] == rp_n[2:0]) && (wp_n[3] != rp_n[3]);
			// the head after this clock: the entry booked now if it is that one, else the one stored there
			h_own <= (do_rd && (of_wp[2:0] == rp_n[2:0])) ? rd_oh : of_own[rp_n[2:0]];
		end
		if (rst)
		begin
			o_rd <= 1'b0;
			o_we <= 1'b0;
			s_v <= 1'b0;
			of_ne <= 1'b0;
			of_full <= 1'b0;
			ast <= A_IDLE;
			of_wp <= 4'd0;
			of_rp <= 4'd0;
			rcnt <= 8'd0;
		end
	end
endmodule
`default_nettype wire
