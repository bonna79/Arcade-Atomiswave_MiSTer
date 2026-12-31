// vram_snap.sv: the renderer's own copy of video memory, as it was when a picture's render was asked for.
//
// The chip draws a picture within milliseconds of STARTRENDER; this core draws it from the next vertical blank on, over
// one or two fields, and the games do not wait: KOF NeoWave writes its fighters' next sprites into video memory (up to
// 600 KB a frame) right after STARTRENDER, and its fighters came out as a mix of two frames' sprites. So the renderer
// reads textures from a second copy of video memory (TEX_BASE in holly_pvr), and this module brings that copy up to
// date only when a render is asked for and no drawing runs: every write beat to video memory, whoever makes it, marks
// its 256-byte block; a pass over the marks copies each marked block from video memory to the copy; `busy` holds the
// picture's first drawing back until the pass is over.
//
// The marks are two sets. Writes mark set g; at STARTRENDER (`req`) g changes, so the pass, which may wait up to a
// field for the last picture's drawing to end, copies only the blocks written before it: a game that loads its next
// scene's textures over this picture's right after STARTRENDER (Knights of Valour before its beast's summon: the
// floor drawn from the summon's codebooks, magenta noise) no longer has them in this picture. A block written both
// before and after STARTRENDER is copied as it is when the pass reaches it. A STARTRENDER while a pass is owed or
// running cannot change sets (the other one is still to be copied): the next pass copies both, as one set did before.
// A block written during a pass is marked in the other set (or again: the mark is cleared before the block is read),
// so it is copied by the next pass.
`default_nettype none
module vram_snap #(
	parameter logic [25:0] VRAM_BASE = 26'h322_0000,
	parameter logic [25:0] SNAP_BASE = 26'h370_0000
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        w_take,         // a write beat was taken by DDR3 this clock, at word w_word
	input  logic [25:0] w_word,
	input  logic        flip,           // a render was asked for (STARTRENDER, a pulse): writes from here on are the next
	                                    // picture's
	input  logic        req,            // ... and its picture is handed over to be shown (a pulse, with `flip` or after it):
	                                    // the pass over the writes made before `flip` is owed
	input  logic        hold,           // a drawing runs: no pass now
	output logic        busy,           // a pass is owed or running
	output logic        merge,          // a pass that takes both sets is owed or running: it copies writes made after the
	                                    // last STARTRENDER too (holly_pvr holds that picture's render done back meanwhile)
	output logic [23:0] dbg,            // {state, owed, something marked, the set written, both sets, 2'b00, the block being copied}
	// DDR3 master
	output logic        m_rd,
	output logic        m_we,
	output logic [25:0] m_addr,
	output logic [7:0]  m_burst,
	output logic [63:0] m_wdata,
	output logic [7:0]  m_be,
	input  logic        m_busy,
	input  logic        m_rvalid,
	input  logic [63:0] m_rdata
);
	// the marks: one bit a block of 32 words, 32768 blocks, in two sets; four banks a set (the block's low bits), so that
	// a pass looks at four blocks a clock: 8,192 clocks over all the marks (65,536 until 2026-12-31, one block every
	// other clock: 4.9% of a field in which a hand-over found the blank with the copy running)
	wire  [25:0] w_d = w_word - VRAM_BASE;
	wire         w_hit = w_take && (w_d[25:20] == 6'd0);
	logic        g;                     // the set writes mark
	logic        late;                  // a render was asked for while a pass was owed or running: the next pass takes both
	logic        sb, ss;                // the pass takes both sets, or set ss
	logic [1:0]  any;                   // something was marked in set k since a pass last began over it
	logic        owed;
	logic        closed;                // a set was closed by `flip`, its `req` still to come
	logic        rpend;
	logic        fpend;                 // a `flip` came with the last picture's pass still owed or running: the sets
	                                    // change when that pass is over (the writes meanwhile are in this picture too)

	typedef enum logic [2:0] { S_IDLE, S_SCAN, S_TEST, S_RD, S_RDW, S_WR, S_PICK } st_t;
	st_t         st;
	logic [14:0] idx;                   // the block being copied
	logic [13:0] rp;                    // the group of four blocks whose marks are read in this clock (bit 13: past the last)
	logic [12:0] grp;                   // ... and the last one read, whose marks mq holds
	logic        rv;                    // mq holds a group's marks, not looked at yet
	logic [3:0]  left;                  // the group's marked blocks still to copy
	logic [3:0]  mq0, mq1;
	wire  [3:0]  mq = sb ? (mq0 | mq1) : ss ? mq1 : mq0;
	wire  [1:0]  low = left[0] ? 2'd0 : left[1] ? 2'd1 : left[2] ? 2'd2 : 2'd3;
	logic        clr;
	(* ramstyle = "MLAB, no_rw_check" *) logic [63:0] buf_m [0:31];
	logic [5:0]  n;
	logic [63:0] bq;
	// the word the next clock's write beat carries
	wire  [4:0]  b_ra = (st == S_RDW) ? 5'd0 : (st == S_WR && !m_busy) ? n[4:0] + 5'd1 : n[4:0];

	// one write port for each set's marks: a write's mark first, then a pass's clearing (it waits a clock for the
	// port), then the clearing a block's read leaves owed: when the read is taken, the block's mark in the set being
	// written goes too (rc_*: the copy holds every write the port took before the read, and the next pass need not copy
	// it again, where a write after the next STARTRENDER could reach it). It waits for its set's port; a write to that
	// block meanwhile, or in the read's clock, keeps the mark.
	logic        rc_p, rc_s;
	logic [14:0] rc_i;
	wire         rc_go0 = rc_p && !rc_s && !(w_hit && !g) && !(clr && (sb || !ss));
	wire         rc_go1 = rc_p && rc_s && !(w_hit && g) && !(clr && (sb || ss));
	wire         we0 = (w_hit && !g) || (clr && (sb || !ss)) || rc_go0;
	wire         we1 = (w_hit && g) || (clr && (sb || ss)) || rc_go1;
	wire  [14:0] wa0 = (w_hit && !g) ? w_d[19:5] : (clr && (sb || !ss)) ? idx : rc_i;
	wire  [14:0] wa1 = (w_hit && g) ? w_d[19:5] : (clr && (sb || ss)) ? idx : rc_i;
	genvar k;                           // (declared here: Quartus 17 does not take it inside the for)
	generate
		for (k = 0; k < 4; k = k + 1)
		begin : bk
			(* ramstyle = "M10K, no_rw_check" *) logic mark0 [0:8191];
			(* ramstyle = "M10K, no_rw_check" *) logic mark1 [0:8191];
			always_ff @(posedge clk)
			begin
				if (we0 && wa0[1:0] == 2'(k)) mark0[wa0[14:2]] <= w_hit && !g;
				if (we1 && wa1[1:0] == 2'(k)) mark1[wa1[14:2]] <= w_hit && g;
				mq0[k] <= mark0[rp[12:0]];
				mq1[k] <= mark1[rp[12:0]];
			end
		end
	endgenerate
	always_ff @(posedge clk)
	begin
		if (rc_go0 || rc_go1 || (w_hit && w_d[19:5] == rc_i && g == rc_s)) rc_p <= 1'b0;
		if (st == S_RD && !m_busy && !(w_hit && w_d[19:5] == idx)) begin rc_p <= 1'b1; rc_i <= idx; rc_s <= g; end
		if (rst) rc_p <= 1'b0;
	end
	always_ff @(posedge clk)
	begin
		if (m_rvalid && st == S_RDW) buf_m[n[4:0]] <= m_rdata;
		bq <= buf_m[b_ra];
	end

	assign busy = owed || rpend || (st != S_IDLE);
	assign merge = late || fpend || (st != S_IDLE && sb);
	assign dbg = {st, owed, |any, g, sb, 1'b0, 1'b0, idx};
	assign m_rd = (st == S_RD);
	assign m_we = (st == S_WR);
	assign m_addr = ((st == S_WR) ? SNAP_BASE : VRAM_BASE) + {6'd0, idx, 5'd0};
	assign m_burst = 8'd32;
	assign m_wdata = bq;
	assign m_be = 8'hFF;

	always_ff @(posedge clk)
	begin
		clr <= 1'b0;
		case (st)
			S_IDLE:
				if (owed && !hold)
				begin
					// the set the last STARTRENDER closed (the other one), or both
					owed <= 1'b0; late <= 1'b0;
					sb <= late; ss <= !g;
					if (late ? (any != 2'b00) : any[!g])
					begin
						st <= S_SCAN; rp <= 14'd0; rv <= 1'b0;
						if (late) any <= 2'b00; else any[!g] <= 1'b0;
					end
				end
			S_SCAN:                             // four marks a clock, looked at the clock after they are read
				if (rv && mq != 4'd0) begin left <= mq; rp <= {1'b0, grp} + 14'd1; rv <= 1'b0; st <= S_PICK; end
				else if (rp[13]) begin rv <= 1'b0; st <= S_IDLE; end
				else begin grp <= rp[12:0]; rv <= 1'b1; rp <= rp + 14'd1; end
			S_PICK:                             // the group's next marked block: its mark goes, then it is read
			begin
				idx <= {grp, low}; left[low] <= 1'b0;
				clr <= 1'b1;
				st <= S_TEST;
			end
			S_TEST:                             // the mark is being cleared (or the clearing waits for a write's mark)
				if (w_hit) clr <= 1'b1;
				else st <= S_RD;
			S_RD:
				if (!m_busy) begin n <= 6'd0; st <= S_RDW; end
			S_RDW:
				if (m_rvalid)
				begin
					n <= n + 6'd1;
					if (n == 6'd31) begin n <= 6'd0; st <= S_WR; end
				end
			S_WR:
				if (!m_busy)
				begin
					n <= n + 6'd1;
					if (n == 6'd31) st <= (left != 4'd0) ? S_PICK : S_SCAN;
				end
			default: st <= S_IDLE;
		endcase
		if (w_hit) any[g] <= 1'b1;
		// STARTRENDER and the hand-over were one pulse until 2026-12-10. With the TA's FIFO holding a whole picture the
		// lists are finished up to a field and more after STARTRENDER, and the hand-over comes after that: the sets
		// change at STARTRENDER, as they are meant to, and the pass is owed from the hand-over.
		// A STARTRENDER that finds the last picture's pass still owed or running waits for its change of sets (fpend)
		// until that pass is over, and holly_pvr holds its render done back meanwhile (merge): the last picture's copy
		// stays as its own STARTRENDER left it (until 2026-12-10 the pass then took both sets, and the last picture
		// had the next one's textures).
		// A hand-over that comes before that change waits with it (rpend). A STARTRENDER while one waits already is
		// one with it: the sets cannot tell their pictures apart (a game two pictures ahead).
		begin
			logic so, c, r;
			so = 1'b0; c = closed; r = rpend;
			if (req)
			begin
				if (c) begin so = 1'b1; c = 1'b0; end       // the closed set's pass
				else if (fpend || flip) r = 1'b1;
				else so = 1'b1;
			end
			if ((flip || fpend) && st == S_IDLE && !owed && !so && !c)
			begin
				// the marks so far are this picture's: later writes mark the other set, which its last pass left empty
				g <= !g; fpend <= 1'b0;
				if (r) begin so = 1'b1; r = 1'b0; end
				else c = 1'b1;
			end
			else if (flip) fpend <= 1'b1;
			if (so) owed <= 1'b1;
			closed <= c; rpend <= r;
		end
		// (after a reset both sets may hold marks: the first pass takes both)
		if (rst) begin st <= S_IDLE; owed <= 1'b0; closed <= 1'b0; fpend <= 1'b0; rpend <= 1'b0; clr <= 1'b0; any <= 2'b11; late <= 1'b1; g <= 1'b0; sb <= 1'b1; ss <= 1'b0; end
	end
endmodule
`default_nettype wire
