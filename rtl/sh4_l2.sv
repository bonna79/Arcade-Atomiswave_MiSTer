// sh4_l2.sv: the second-level cache, on the CPU's clock between the SH-4 (sh4_cache.sv's bus) and cpu_bridge.sv. Main
// RAM's lines (32 bytes) in block RAM: 128 KB, two ways of 2048 sets (the set is the address's bits 15:5, the tag its
// bits 23:16; the way least recently used is replaced). It was in aw_bus.sv, behind the bridge and direct-mapped: a
// line found cost the CPU nine clocks to its first longword, most of them the two crossings, and the games' code and
// data pushed each other out (KOF XI in a fight: 10,000 DDR3 reads a frame, 7,300 with two ways). Here the first
// longword is there the clock after the request (straight from the block RAM's output: the lookup's clock) and the
// rest follow one a clock.
//
// It holds what DDR3 holds once the CPU's posted writes have landed:
//   - a line read of main RAM that is found is answered from here (8 longwords from the one asked for, wrapping), a
//     single read too; one that is not goes to the bridge as a line read and its answers are put in as they pass (a
//     single read's too: the BIOS and the games' loaders run with the SH-4's caches off);
//   - reading ahead: a line read that misses asks for eight lines (size 3: aw_bus.sv makes one DDR3 burst of it);
//     the CPU has its line as ever, the seven after it follow into the cache. Most of a DDR3 read is its latency,
//     and what a game reads next is mostly what lies after: with every miss bringing four lines (not only one that
//     follows the last, as this first did) KOF XI's fight frame went to DDR3 4,300 times, not 7,300, and with eight
//     3,000 times;
//   - reading down: a line read that misses just below the first line of one of the last two fills read ahead is a
//     stream walking down (a backward copy: Isuka's memmove, 8,400 DDR3 reads a field in its demo fight, each waiting
//     for the last's seven lines above it): the eight lines that end at it are read (the first line's set's tags read
//     first, S_DTAG), all behind the CPU's back, and the CPU's line, the last, is answered from here when they are in;
//   - reading on: a line read that is found, with the line after it not here, has the eight lines from that one on read,
//     all behind the CPU's back (its set's tags are read in the found line's lookup clock, the request goes out while
//     the line is given). A long walk up through memory a line at a time then finds most lines here. (Tried first in
//     2026-12 from S_IDLE, where a write-back's r_write could go out with it: see docs/system.md);
//   - the seven lines arrive behind the CPU's back (bk_act): once the CPU has its line, its next reads of main RAM
//     are looked up and answered while the rest come in (56 answers, most of a DDR3 read's time again). Such a read
//     changes nothing here (not even which way is replaced next); one that is not found, or is in the set the
//     arriving line is being put in, waits for the last answer and is looked up again, and writes and everything
//     outside main RAM wait at the door. While a line found in a set is given out, the arriving lines do not enter
//     that set;
//   - a line write puts its line in (if all its bytes are written), a single write changes the line if it is here;
//     both go on to the bridge as before;
//   - everything else passes through, a clock later each way.
// Another's write to main RAM (the cartridge's, Maple's or the G2 DMA) comes as a token in the bridge's answers, in
// order with them: it empties its set (both ways: the token has the line's index, not its tag), and a fill or a line
// write under way there is not marked valid. In order means that whatever told the CPU the DMA was done (an answer,
// or an interrupt, which takes longer) comes after the token. A token for the whole cache (too many waiting on the
// system's side), the system's reset and switching the cache on empty it: a sweep of the tags during which nothing is
// found or put in.
//
// A set's tags are one word: {the way to replace next, way 1's valid and tag, way 0's valid and tag}. A fill or a line
// write keeps the word as it will write it back (tw); a token for that set clears it too.
`default_nettype none
module sh4_l2 #(
	parameter int AL = 8                // lines a miss reads ahead (with its own; 2 to 8), and reads down
) (
	input  logic        clk,
	input  logic        rst,            // the system's reset on this clock (cpu_bridge's rst_c)
	input  logic        cpu_rst_n,      // the CPU's own reset: its transaction is dropped
	input  logic        dis,            // off (any clock: taken through two flip-flops)
	IBus_1.slave        C,              // the CPU
	IBus_1.master       B,              // cpu_bridge
	input  logic        b_pair,         // its answer is two longwords (a line read ahead: taken together)
	input  logic [31:0] b_data2,
	input  logic        tok_valid,
	input  logic        tok_all,
	input  logic [11:0] tok_idx,        // the line's address bits 16:5
	output logic        tok_take,
	output logic [4:0]  dbg_ev          // pulses for a debug build's counters: a token, a line found, not found, a single read found, not
);
	typedef enum logic [2:0] { S_IDLE, S_LOOK, S_HIT, S_RSP, S_WAITB, S_RELOOK, S_DTAG, S_DGO } st_t;
	st_t st;
	// the request held: on its way to the bridge (f_valid), or being looked up
	logic        r_write, r_burst, f_valid, f_burst;
	logic [1:0]  r_size;
	logic [28:0] r_addr;
	logic [31:0] r_wdata;
	logic [3:0]  r_wstrb;
	// the answer to the CPU
	logic        o_valid;
	logic [31:0] o_data;

	logic [6:0]  n;                     // answers to come
	logic [3:0]  hn;                    // S_HIT: longwords given
	logic        hw;                    // S_HIT: the line's way
	logic        filling;               // S_RSP: a line's answers go into the cache
	logic        sfill;                 // the fill is a single read's: the CPU has the first answer only
	logic [5:0]  fk;                    // the answers taken
	logic        ahead;                 // eight lines' answers come: the first line's for the CPU, the rest for here
	logic        bk_act;                // ... and the CPU has its line: the rest arrive behind its back
	logic [18:0] b_base;                // the fill's first line
	logic [2:0]  b_word;                // ... and the longword it began with
	logic [18:0] nt;                    // the next line's set's tags, read when the tags' read port was free
	logic        nt_ok, rd_n;
	logic [2:0]  rd_fk;
	logic        tconf;                 // the request's set's tags were written as they were read
	logic        taint;                 // a line of the fill (the line write) was written by another meanwhile
	logic [2:0]  wb;                    // line write: beats taken
	logic        u_pend;                // a write to main RAM taken last clock: the cache's part of it now
	logic [2:0]  u_beat;                // its beat (a line write)
	logic        lw_full;               // the line write's bytes so far were all written
	logic        kill;                  // a token (or the sweep) emptied this set as the request was taken
	logic        drain;                 // the CPU was reset with a read's answers still to come: they are taken for nobody
	logic        way;                   // the way of the line in hand (a fill's, a line write's)
	logic [18:0] tw;                    // its set's tags, as they will be written back
	logic        nkill;                 // a token emptied the next line's set while its tags were read ahead
	logic [28:0] f_addr;                // the bridge's request address (a fill reading down starts below the CPU's line)
	logic [18:0] lb0, lb1;              // the first lines of the last two fills read ahead (0: none)
	logic [1:0]  pst;                   // reading on: 1 the next line's set's tags are out of their RAM, 2 they are in ptq
	logic [18:0] ptq;
	logic        p_hit;                 // ... the next line is there
	logic [18:0] p_line;                // ... the next line

	logic        sw_on;
	logic [10:0] sw_i;
	logic [1:0]  dis_s;
	logic        dis_q;
	wire         off = sw_on || dis_s[1] || dis_q;

	wire         c_main = C.req_addr[28:26] == 3'd3;
	wire         o_free = !o_valid || C.rsp_ready;
	assign C.req_ready = (st == S_IDLE) && !o_valid && (!f_valid || B.req_ready) && !(u_pend && !r_burst) &&
	                     !(bk_act && (C.req_write || !c_main)) && !drain && !(wack && C.req_write);
`ifdef XA
	// a write is answered as its last beat is taken; the bridge's answer to it, a clock or two later, is taken for nobody
	logic        wack;
`else
	wire         wack = 1'b0;
`endif
	wire         c_take = C.req_valid && C.req_ready;
	// a line found is given straight from the data RAM's output: its first longword in the lookup's clock, the next
	// each clock the CPU takes one (the read address moves on only then)
	logic        lk_hit;
	logic [31:0] h_data;
	// ... or two longwords a clock where the CPU's cache asked for pairs (an operand fill: four beats)
	logic        r_pairs;
	logic [31:0] h_de, h_do;
	wire         h_give = lk_hit || (st == S_HIT);
	wire         h_took = h_give && !o_valid && C.rsp_ready;
	assign C.rsp_valid = o_valid || h_give;
	assign C.rsp_rdata = o_valid ? o_data : r_pairs ? h_de : h_data;
	assign C.rsp_rdata2 = h_do;
	assign C.rsp_two = !o_valid && h_give && r_pairs;
	assign C.rsp_fault = 1'b0;
	assign C.wr_hold = bk_act;
`ifdef XW
	logic        ln_ev;                 // a line read ahead is in since the last look
`endif

	assign B.req_valid = f_valid;
	assign B.req_write = r_write;
	assign B.req_burst = f_burst;
	assign B.req_size = r_size;
	assign B.req_addr = {3'd0, f_addr};
	assign B.req_wdata = r_wdata;
	assign B.req_wstrb = r_wstrb;
	assign B.req_lock = 1'b0;
	assign B.req_dack = 1'b0;
	assign B.req_dack_ch = 1'b0;
	assign B.req_saddr = 1'b0;
	assign B.req_pairs = 1'b0;
	// an answer goes to the CPU if it is the first line's (a single read's fill: the first alone)
	wire         rx = (st == S_RSP) || bk_act;                  // answers are being taken
	wire         rxf = rx && filling;
	wire         to_cpu = (st == S_RSP) && (sfill ? (fk == 6'd0) : (fk[5:3] == 3'd0));
	wire  [18:0] f_line = b_base + 19'(fk[5:3]);                // the line an answer of a fill belongs to
	wire  [18:0] n_line = f_line + 19'd1;                       // the line after it (its tags are read ahead)
	wire  [1:0]  bstep = b_pair ? 2'd2 : 2'd1;                  // the longwords of the answer at hand
	wire         line_last = fk[2:0] == (b_pair ? 3'd6 : 3'd7); // ... are its line's last
	wire         fill_last = n == 7'(bstep);                    // ... and the fill's
	// a line's last answer waits for the next line's tags; the arriving lines keep out of a set being given out
	wire         last_wait = rxf && ahead && line_last && !fill_last && !nt_ok;
	wire         bk_hold = (st == S_LOOK || st == S_HIT) && (r_addr[15:5] == f_line[10:0]);
	assign B.rsp_ready = (drain || wack) ? 1'b1 : (st == S_RSP) ? ((o_free || !to_cpu) && !last_wait) : (bk_act && !bk_hold && !last_wait);
	wire         b_rsp = B.rsp_valid && B.rsp_ready && !wack;

	// ---------------------------------------------------------------- the tags' words
	function automatic logic [18:0] t_put(input logic [18:0] w, input logic wy, input logic v, input logic [7:0] tg);
		return wy ? {1'b0, v, tg, w[8:0]} : {1'b1, w[17:9], v, tg};
	endfunction
	function automatic logic [18:0] t_drop(input logic [18:0] w, input logic wy);
		return wy ? {w[18], 1'b0, w[16:0]} : {w[18:9], 1'b0, w[7:0]};
	endfunction
	function automatic logic [1:0] t_hit(input logic [18:0] w, input logic [7:0] tg);     // {found, its way}
		logic h0, h1;
		h0 = w[8] && (w[7:0] == tg);
		h1 = w[17] && (w[16:9] == tg);
		return {h0 || h1, h1 && !h0};
	endfunction
	function automatic logic t_has(input logic [18:0] w, input logic [7:0] tg);
		return (w[8] && (w[7:0] == tg)) || (w[17] && (w[16:9] == tg));
	endfunction
	function automatic logic t_vic(input logic [18:0] w);        // the way a new line takes
		return !w[8] ? 1'b0 : !w[17] ? 1'b1 : w[18];
	endfunction

	// ---------------------------------------------------------------- the memories
	wire  [10:0] r_set = r_addr[15:5];
	wire  [7:0]  r_tag = r_addr[23:16];
	wire  [2:0]  f_word = (fk[5:3] == 3'd0) ? b_word + fk[2:0] : fk[2:0];
	wire         go_ahead = r_burst && !off && (r_addr[23:5] <= 19'(19'h80000 - AL));
	wire  [18:0] r_line = r_addr[23:5];
	wire         go_on = r_burst && !off && !bk_act && (r_addr[23:5] < 19'(19'h80000 - AL));     // (a line found)
	wire         go_down = r_burst && !off && (r_line >= 19'(AL - 1)) &&
	                       ((lb0 != 19'd0 && r_line == lb0 - 19'd1) || (lb1 != 19'd0 && r_line == lb1 - 19'd1));
	wire  [10:0] tok_set = tok_idx[10:0];
	logic [18:0] t_q;
	logic [31:0] d0e_q, d0o_q, d1e_q, d1o_q;
	logic        d_pair, d_sel;
	logic [31:0] d_wd2;
	logic        t_we;
	logic [1:0]  d_we;
	logic [10:0] t_wa, t_ra;
	logic [18:0] t_wd;
	logic [13:0] d_wa, d_ra;
	logic [2:0]  d_lo0, d_lo1;          // d_ra's longword: if the one given is not taken this clock, and if it is
	logic [3:0]  d_be;
	logic [31:0] d_wd;
	logic        fsm_tw;                // the transaction writes a tag this clock
	wire  [18:0] tqe = kill ? 19'd0 : t_q;
	wire  [1:0]  th = t_hit(tqe, r_tag);
`ifdef XP
	// a read not found while lines read ahead still arrive, and not one of them: its request goes to the bridge at once
	// (aw_bus.sv asks DDR3 for it while the lines before it come back); it is looked up again for its way when they are in
	logic        sent;                  // its request is out
	logic        pm;                    // the look says it may go
	logic        in_ah;                 // it is one of the arriving lines (a clock ago)
	logic        taint2;                // a line of it was written by another since
	logic        drain2;                // the CPU was reset with two fills owed
`else
	wire         sent = 1'b0;
`endif
	wire         hit = th[1] && !off && !sent;
	wire         hway = th[0];
	wire         vway = t_vic(tqe);
	wire         lway = th[1] ? hway : vway;                    // a line write's way (its first beat)
	wire         fill_go = !hit && !off && !r_write;            // S_LOOK: the line is fetched and put in
	wire         f_end = b_rsp && filling && line_last;         // a line's last answer
	// a request looked up while lines arrive: answered if found outside the arriving line's set, else it waits
	wire         look_wait = tconf || (bk_act && (!hit || r_set == f_line[10:0]));
	wire         rd_front = (st == S_IDLE) && (c_take || !(rx && ahead));
	// 2026-12-17 (115.7 MHz): a hit is no longer answered in S_LOOK itself (the tags' read, their compare and the way's
	// choice into the CPU's cache RAMs were 1,300 failing paths): S_LOOK keeps the way (hw) and S_HIT answers from the
	// clock after, one clock more for a hit in L2. LK_EARLY 1: the old answer in S_LOOK.
	localparam bit LK_EARLY = 1'b0;
	assign lk_hit = LK_EARLY && (st == S_LOOK) && hit && !look_wait && !u_pend;
	always_comb
	begin
		// tags: the sweep, the transaction, a token
		fsm_tw = 1'b0; t_wa = r_set; t_wd = 19'd0;
		d_we = 2'b00; d_wa = {r_set, r_addr[4:2]}; d_be = 4'hF; d_wd = r_wdata; d_pair = 1'b0; d_wd2 = b_data2;
		if (u_pend)
		begin
			if (r_burst)
			begin
				// a line write's beat: the line out at the first (its way chosen), in at the last
				d_be = r_wstrb;
				if (u_beat == 3'd0) begin d_we[lway] = 1'b1; fsm_tw = 1'b1; t_wd = t_drop(tqe, lway); end
				else d_we[way] = 1'b1;
				if (u_beat == 3'd7) begin fsm_tw = 1'b1; t_wd = t_put(tw, way, lw_full && (&r_wstrb) && !taint && !off, r_tag); end
			end
			else if (hit) begin d_we[hway] = 1'b1; d_be = r_wstrb; end
		end
		else
		begin
			if (st == S_LOOK && !look_wait)
			begin
				// found: the other way is the one to replace next; a fill starts: the line it replaces is out
				if (hit) begin if (!bk_act && tqe[18] != !hway) begin fsm_tw = 1'b1; t_wd = {!hway, tqe[17:0]}; end end
				else if (fill_go && !go_down) begin fsm_tw = 1'b1; t_wd = t_drop(tqe, vway); end
			end
			if (rxf)
			begin
				d_wa = {f_line[10:0], f_word}; d_wd = B.rsp_rdata; d_pair = b_pair;
				if (b_rsp) d_we[way] = 1'b1;
				if (f_end) begin fsm_tw = 1'b1; t_wa = f_line[10:0]; t_wd = t_put(tw, way, !taint && !off, f_line[18:11]); end
			end
		end
		t_we = fsm_tw;
		tok_take = 1'b0;
		if (sw_on) begin t_we = 1'b1; t_wa = sw_i; t_wd = 19'd0; tok_take = tok_valid; end
		// a token waits while tags are read here to be written back later (a lookup, reading down, reading on; the next
		// line's of a fill are nkill's), and while the transaction writes a tag: a line write's first beat and its last
		// (a fill's last answer cannot come with a token: they are one queue)
		else if (tok_valid && st != S_LOOK && st != S_DTAG && st != S_DGO && pst == 2'd0 &&
		         !(u_pend && r_burst && (u_beat == 3'd0 || u_beat == 3'd7))) begin tok_take = 1'b1; t_we = !tok_all; t_wa = tok_set; t_wd = 19'd0; end
		// the tags read: the request's set as it is taken (or looked up again); else, during a fill of eight lines,
		// the next line's set
		if (rd_front) t_ra = C.req_addr[15:5];
		else if (st == S_RELOOK) t_ra = r_set;
		else if (st == S_DTAG) t_ra = b_base[10:0];
		else if (rx && ahead) t_ra = n_line[10:0];
		else t_ra = r_set + 11'd1;              // (reading on)
		// the data read: the longword asked for as the request is taken, then the next to give. Both next longwords
		// (the CPU takes the one given this clock, or not) are formed before h_took, which only picks one: h_took comes
		// late from the CPU's cache (its rsp_ready), and the adders behind it, with the address's fan-out to the four
		// data RAMs, missed 115.7 MHz (2026-12-13; the same addresses as before)
		if (st == S_IDLE) d_ra = {C.req_addr[15:5], C.req_addr[4:2]};
		else d_ra = {r_set, h_took ? d_lo1 : d_lo0};
	end
	// the longword to read next if the one given is not taken this clock (d_lo0), and if it is (d_lo1)
	always_comb
	begin
		if (st == S_RELOOK) begin d_lo0 = r_addr[4:2]; d_lo1 = r_addr[4:2]; end
		else if (st == S_LOOK) begin
			d_lo0 = r_addr[4:2];
			d_lo1 = r_addr[4:2] + (r_pairs ? 3'd2 : 3'd1);
		end
		else begin
			d_lo0 = r_addr[4:2] + (r_pairs ? {hn[1:0], 1'b0} : hn[2:0]);
			d_lo1 = r_addr[4:2] + (r_pairs ? {hn[1:0] + 2'd1, 1'b0} : hn[2:0] + 3'd1);
		end
	end
	(* ramstyle = "M10K, no_rw_check" *) logic [18:0] tags [0:2047];
	always_ff @(posedge clk)
	begin
		if (t_we) tags[t_wa] <= t_wd;
		t_q <= tags[t_ra];
	end
	// a way's data: its lines' even longwords and their odd ones apart, so that a pair is written in one clock
	wire         we_e = d_pair || !d_wa[0];
	wire         we_o = d_pair || d_wa[0];
	wire  [31:0] d_wdo = d_pair ? d_wd2 : d_wd;
	bram_be #(.W(32), .D(8192), .LANE(32), .WDLY(1)) u_d0e (.clk, .we(d_we[0] && we_e), .wa(d_wa[13:1]), .be(d_be), .wd(d_wd), .ra(d_ra[13:1]), .rq(d0e_q));
	bram_be #(.W(32), .D(8192), .LANE(32), .WDLY(1)) u_d0o (.clk, .we(d_we[0] && we_o), .wa(d_wa[13:1]), .be(d_be), .wd(d_wdo), .ra(d_ra[13:1]), .rq(d0o_q));
	bram_be #(.W(32), .D(8192), .LANE(32), .WDLY(1)) u_d1e (.clk, .we(d_we[1] && we_e), .wa(d_wa[13:1]), .be(d_be), .wd(d_wd), .ra(d_ra[13:1]), .rq(d1e_q));
	bram_be #(.W(32), .D(8192), .LANE(32), .WDLY(1)) u_d1o (.clk, .we(d_we[1] && we_o), .wa(d_wa[13:1]), .be(d_be), .wd(d_wdo), .ra(d_ra[13:1]), .rq(d1o_q));
	always_ff @(posedge clk) d_sel <= d_ra[0];
	// synthesis translate_off
`ifdef XP
	always_ff @(posedge clk) if (!rst && cpu_rst_n && st == S_LOOK && sent && !look_wait && (th[1] || bk_act)) $fatal(1, "sh4_l2: a line asked for ahead is here already");
`endif
	always_ff @(posedge clk) if (!rst && !sw_on && tok_take && fsm_tw) $fatal(1, "sh4_l2: a token took the tags' write port from the transaction");
	// the data RAMs with the write a clock late (WDLY) against copies written at once: every read the same
	logic [31:0] r0e_q, r0o_q, r1e_q, r1o_q;
	bram_be #(.W(32), .D(8192), .LANE(32)) u_r0e (.clk, .we(d_we[0] && we_e), .wa(d_wa[13:1]), .be(d_be), .wd(d_wd), .ra(d_ra[13:1]), .rq(r0e_q));
	bram_be #(.W(32), .D(8192), .LANE(32)) u_r0o (.clk, .we(d_we[0] && we_o), .wa(d_wa[13:1]), .be(d_be), .wd(d_wdo), .ra(d_ra[13:1]), .rq(r0o_q));
	bram_be #(.W(32), .D(8192), .LANE(32)) u_r1e (.clk, .we(d_we[1] && we_e), .wa(d_wa[13:1]), .be(d_be), .wd(d_wd), .ra(d_ra[13:1]), .rq(r1e_q));
	bram_be #(.W(32), .D(8192), .LANE(32)) u_r1o (.clk, .we(d_we[1] && we_o), .wa(d_wa[13:1]), .be(d_be), .wd(d_wdo), .ra(d_ra[13:1]), .rq(r1o_q));
	logic chk_on = 1'b0;
	always_ff @(posedge clk)
	begin
		chk_on <= 1'b1;
		if (chk_on && {d0e_q, d0o_q, d1e_q, d1o_q} !== {r0e_q, r0o_q, r1e_q, r1o_q})
			$fatal(1, "sh4_l2: a data RAM read with the late write differs from the one written at once");
	end
	// synthesis translate_on
	wire  [31:0] d0_q = d_sel ? d0o_q : d0e_q;
	wire  [31:0] d1_q = d_sel ? d1o_q : d1e_q;
	assign h_data = ((LK_EARLY && st == S_LOOK) ? hway : hw) ? d1_q : d0_q;
	assign h_de = ((LK_EARLY && st == S_LOOK) ? hway : hw) ? d1e_q : d0e_q;
	assign h_do = ((LK_EARLY && st == S_LOOK) ? hway : hw) ? d1o_q : d0o_q;

	// ---------------------------------------------------------------- the transaction
	// the set of the line in hand: a fill's current line, else the request's
	wire  [10:0] cur_set = rxf ? f_line[10:0] : r_set;
	wire         tok_one = tok_take && !tok_all;
	wire         tok_next = tok_one && (tok_set == n_line[10:0]);
	always_ff @(posedge clk)
	begin
		dis_s <= {dis_s[0], dis};
		dis_q <= dis_s[1];
		if (sw_on) begin sw_i <= sw_i + 11'd1; if (sw_i == 11'h7FF) sw_on <= 1'b0; end
		// emptied: switched on again, or a token for the whole cache
		if ((dis_q && !dis_s[1]) || (tok_take && tok_all))
		begin
			sw_on <= 1'b1; sw_i <= 11'd0;
			taint <= 1'b1; tw <= 19'd0; nkill <= 1'b1;
		end
		// a token for the line (one of the eight lines) a fill or a line write has under way
		if (tok_one && (tok_set == r_set || (ahead && (tok_set - b_base[10:0]) < 11'(AL)))) taint <= 1'b1;
`ifdef XP
		in_ah <= (r_addr[23:5] - b_base) < 19'(AL);
		if (sent && ((tok_one && (tok_set - r_set) < 11'(AL)) || (tok_take && tok_all) || (dis_q && !dis_s[1]))) taint2 <= 1'b1;
`endif
		if (tok_one && tok_set == cur_set) tw <= 19'd0;
		if (tok_next) nkill <= 1'b1;

		if (o_valid && C.rsp_ready) o_valid <= 1'b0;
		if (f_valid && B.req_ready) f_valid <= 1'b0;
`ifdef XA
		if (wack && B.rsp_valid) wack <= 1'b0;
`endif
		u_pend <= 1'b0;
		kill <= 1'b0;
		tconf <= 1'b0;
		// the next line's tags, when the read port was this fill's
		rd_n <= !rd_front && (st != S_RELOOK) && rx && ahead;
		rd_fk <= fk[5:3];
		if (rd_n && rd_fk == fk[5:3] && !nt_ok) begin nt <= t_q; nt_ok <= 1'b1; end
		if (u_pend && r_burst)
		begin
			lw_full <= (u_beat == 3'd0) ? (&r_wstrb) : (lw_full && (&r_wstrb));
			if (u_beat == 3'd0) begin way <= lway; tw <= t_drop(tqe, lway); end
		end

		case (st)
			S_IDLE:
				if (c_take)
				begin
					r_write <= C.req_write; r_burst <= C.req_burst; r_size <= C.req_size; r_addr <= C.req_addr[28:0];
					f_addr <= C.req_addr[28:0];
					r_pairs <= C.req_pairs && C.req_burst && !C.req_write && c_main;
					r_wdata <= C.req_wdata; r_wstrb <= C.req_wstrb;
					f_burst <= C.req_burst;
					kill <= sw_on || (tok_one && (tok_set == C.req_addr[15:5]));
					tconf <= fsm_tw && (t_wa == C.req_addr[15:5]);
					if (C.req_write)
					begin
						f_valid <= 1'b1;
						u_pend <= c_main;
						u_beat <= wb;
						if (C.req_burst)
						begin
							wb <= wb + 3'd1;
							if (wb == 3'd0 && c_main) taint <= 1'b0;
`ifdef XA
							if (wb == 3'd7) begin o_valid <= 1'b1; wack <= 1'b1; end
						end
						else begin o_valid <= 1'b1; wack <= 1'b1; end
`else
							if (wb == 3'd7) begin st <= S_RSP; n <= 7'd1; end
						end
						else begin st <= S_RSP; n <= 7'd1; end
`endif
					end
					else if (c_main) st <= S_LOOK;
					else
					begin
						f_valid <= 1'b1;
						st <= S_RSP; n <= C.req_burst ? 7'd8 : 7'd1;
					end
					if (!bk_act) begin ahead <= 1'b0; fk <= 6'd0; filling <= 1'b0; sfill <= 1'b0; end
				end
			S_LOOK:
`ifdef XW
				if (look_wait) begin st <= tconf ? S_RELOOK : S_WAITB;
`ifdef XP
					pm <= bk_act && !hit && !tconf && go_ahead && !go_down && !sent;
`endif
				end
`else
				if (look_wait) st <= S_WAITB;
`endif
				else if (hit)
				begin
					hw <= hway;
					if (go_on) pst <= 2'd1;
					p_line <= r_line + 19'd1;
					hn <= 4'(h_took);
					st <= (r_burst || !h_took) ? S_HIT : S_IDLE;
				end
				else if (go_down)
				begin
					// reading down: the first line's set's tags first
					st <= S_DTAG;
					b_base <= r_line - 19'(AL - 1); b_word <= 3'd0;
				end
				else
				begin
					// to the bridge: a line (a single read's line too, unless the cache is off), eight with reading ahead
					if (go_ahead || sent) begin lb0 <= r_line; lb1 <= lb0; end
					if (!sent) f_valid <= 1'b1;
					f_addr <= r_addr;     // (a look again after reading down: its own line)
					f_burst <= r_burst || !off;
					st <= S_RSP; n <= (go_ahead || sent) ? 7'(8 * AL) : (r_burst || !off) ? 7'd8 : 7'd1;
					filling <= !off || sent; sfill <= !r_burst; fk <= 6'd0; nkill <= 1'b0;
`ifdef XP
					taint <= sent && taint2; sent <= 1'b0;
`else
					taint <= 1'b0;
`endif
					ahead <= go_ahead || sent;
					b_base <= r_addr[23:5]; b_word <= r_addr[4:2]; nt_ok <= 1'b0;
					way <= vway; tw <= t_drop(tqe, vway);
					r_size <= (go_ahead || sent) ? 2'd3 : 2'd2;      // (reading down left 3 here: with the cache off since, one line)
				end
			S_HIT:
			begin
				hn <= hn + 4'(h_took);
				if (h_took && hn == (r_pairs ? 4'd3 : r_burst ? 4'd7 : 4'd0)) st <= S_IDLE;
				// reading on (a line takes four clocks at least: this is over before the next request)
				ptq <= t_q;
				p_hit <= t_has(t_q, p_line[18:11]);
				if (pst == 2'd1) pst <= 2'd2;
				if (pst == 2'd2)
				begin
					pst <= 2'd0;
					if (!p_hit)
					begin
						f_valid <= 1'b1; f_burst <= 1'b1; f_addr <= {r_addr[28:24], p_line, 5'd0}; r_size <= 2'd3;
						n <= 7'(8 * AL); filling <= 1'b1; sfill <= 1'b0; fk <= 6'd0; taint <= 1'b0; nkill <= 1'b0; nt_ok <= 1'b0;
						ahead <= 1'b1; bk_act <= 1'b1;
						b_base <= p_line; b_word <= 3'd0;
						way <= t_vic(ptq); tw <= t_drop(ptq, t_vic(ptq));
					end
				end
			end
			S_RSP: ;                            // (the answers: below)
`ifdef XW
`ifdef XP
			S_WAITB:
			begin
				pm <= 1'b0;
				if (pm && !in_ah && bk_act && !f_valid)
				begin
					f_valid <= 1'b1; f_burst <= 1'b1; f_addr <= r_addr; r_size <= 2'd3;
					sent <= 1'b1; taint2 <= 1'b0;
				end
				else if (!bk_act || (ln_ev && !sent)) begin st <= S_RELOOK; ln_ev <= 1'b0; end
			end
`else
			S_WAITB: if (!bk_act || ln_ev) begin st <= S_RELOOK; ln_ev <= 1'b0; end      // (looked up again at each line that is in)
`endif
`else
			S_WAITB: if (!bk_act) st <= S_RELOOK;
`endif
			S_DTAG:
			begin
				st <= S_DGO;
			end
			S_DGO:
			begin
				// the eight lines ending at the CPU's, all behind its back; it waits (S_WAITB) and looks its line up again
				logic [1:0]  dh;
				dh = t_hit(t_q, b_base[18:11]);
				way <= dh[1] ? dh[0] : t_vic(t_q);
				tw <= dh[1] ? t_q : t_drop(t_q, t_vic(t_q));
				f_valid <= 1'b1; f_burst <= 1'b1; f_addr <= {r_addr[28:24], b_base, 5'd0}; r_size <= 2'd3;
				n <= 7'(8 * AL); filling <= 1'b1; sfill <= 1'b0; fk <= 6'd0; taint <= 1'b0; nkill <= 1'b0; nt_ok <= 1'b0;
				ahead <= 1'b1; bk_act <= 1'b1;
				lb0 <= b_base; lb1 <= lb0;
				st <= S_WAITB;
			end
			S_RELOOK:
			begin
				kill <= sw_on || (tok_one && (tok_set == r_set));
`ifdef XW
				tconf <= fsm_tw && (t_wa == r_set);
`endif
				st <= S_LOOK;
			end
			default: st <= S_IDLE;
		endcase

		// the answers: the transaction's (S_RSP), or a fill's lines after the CPU's own
		if (b_rsp)
		begin
			if (to_cpu) begin o_valid <= 1'b1; o_data <= B.rsp_rdata; end
			fk <= fk + 6'(bstep);
			n <= n - 7'(bstep);
			if (fill_last)
			begin
				filling <= 1'b0; ahead <= 1'b0; bk_act <= 1'b0;
				if (st == S_RSP) st <= S_IDLE;
			end
			// the CPU has its line: the rest behind its back
			else if (st == S_RSP && filling && ahead && fk == 6'd7) begin st <= S_IDLE; bk_act <= 1'b1; end
			// the next of eight lines: its set's tags (read ahead; emptied by a token meanwhile), its way
			if (f_end && ahead && !fill_last)
			begin
				logic [18:0] nx;
				logic [1:0] nh;
				nx = (nkill || tok_next) ? 19'd0 : nt;
				nh = t_hit(nx, n_line[18:11]);
				way <= nh[1] ? nh[0] : t_vic(nx);
				tw <= nh[1] ? nx : t_drop(nx, t_vic(nx));
				nkill <= 1'b0;
				nt_ok <= 1'b0;
`ifdef XW
				ln_ev <= 1'b1;
`endif
			end
		end

		if (drain && B.rsp_valid && !wack)
		begin
			n <= n - 7'(bstep);
`ifdef XP
			if (fill_last) begin drain <= drain2; drain2 <= 1'b0; if (drain2) n <= 7'(8 * AL); end
`else
			if (fill_last) drain <= 1'b0;
`endif
		end
		if (!cpu_rst_n)
		begin
			// (a request the bridge has not taken is dropped here; a read it has is answered all the same)
			// (with a second fill asked, `sent`, the request waiting is the second's: the first's answers are owed all the same)
`ifdef XP
			if ((bk_act || (st == S_RSP && !r_write)) && (sent || !(f_valid && !B.req_ready)) && !(b_rsp && fill_last)) drain <= 1'b1;
`else
			if ((bk_act || (st == S_RSP && !r_write)) && !(f_valid && !B.req_ready) && !(b_rsp && fill_last)) drain <= 1'b1;
`endif
`ifdef XP
			// (two fills owed: one after the other; the first over, or its last answer now, the second alone)
			if (sent && !(f_valid && !B.req_ready))
			begin
				drain <= 1'b1;
				if (bk_act && !(b_rsp && fill_last)) drain2 <= 1'b1; else n <= 7'(8 * AL);
			end
			sent <= 1'b0; pm <= 1'b0;
`endif
			if (rxf) begin sw_on <= 1'b1; sw_i <= 11'd0; end                        // lines half written: all out
			st <= S_IDLE; pst <= 2'd0; f_valid <= 1'b0; o_valid <= 1'b0; wb <= 3'd0; u_pend <= 1'b0; filling <= 1'b0; ahead <= 1'b0;
			bk_act <= 1'b0;
`ifdef XA
			wack <= 1'b0;
`endif
		end
		if (rst)
		begin
			st <= S_IDLE; pst <= 2'd0; f_valid <= 1'b0; o_valid <= 1'b0; wb <= 3'd0; u_pend <= 1'b0; filling <= 1'b0; ahead <= 1'b0;
			sw_on <= 1'b1; sw_i <= 11'd0; taint <= 1'b0; kill <= 1'b0; dis_q <= 1'b0; sfill <= 1'b0;
			bk_act <= 1'b0; drain <= 1'b0; nt_ok <= 1'b0; tconf <= 1'b0; lb0 <= 19'd0; lb1 <= 19'd0;
`ifdef XW
			ln_ev <= 1'b0;
`endif
`ifdef XA
			wack <= 1'b0;
`endif
`ifdef XP
			sent <= 1'b0; pm <= 1'b0; drain2 <= 1'b0;
`endif
		end
	end

	always_ff @(posedge clk)
		dbg_ev <= {(st == S_LOOK && !look_wait && !r_burst && !hit), (st == S_LOOK && !look_wait && !r_burst && hit),
			(st == S_LOOK && !look_wait && r_burst && !hit), (st == S_LOOK && !look_wait && r_burst && hit), tok_take && !sw_on};
`ifdef L2_STATS
`ifndef L2_STATS_LOG
`define L2_STATS_LOG 26
`endif
	longint unsigned c_clk, c_lh, c_lm, c_sh, c_sm, c_wl, c_ws, c_tok, c_swp, c_ah, c_dn;
	always_ff @(posedge clk)
	begin
		c_clk <= c_clk + 1;
		if (st == S_LOOK && !look_wait) begin
			if (r_burst) begin if (hit) c_lh <= c_lh + 1; else c_lm <= c_lm + 1; end
			else begin if (hit) c_sh <= c_sh + 1; else c_sm <= c_sm + 1; end
			if (!hit && go_ahead) c_ah <= c_ah + 1;
		end
		if (u_pend && r_burst && u_beat == 3'd7) c_wl <= c_wl + 1;
		if (u_pend && !r_burst) c_ws <= c_ws + 1;
		if (tok_take && !sw_on) c_tok <= c_tok + 1;
		if (tok_take && tok_all) c_swp <= c_swp + 1;
		if (st == S_DGO) c_dn <= c_dn + 1;
		if (c_clk[`L2_STATS_LOG-1:0] == '1)
			$display("L2: line hit %0d miss %0d, single hit %0d miss %0d, line writes %0d, single writes %0d, tokens %0d, sweeps %0d of %0d, read ahead %0d, down %0d",
				c_lh, c_lm, c_sh, c_sm, c_wl, c_ws, c_tok, c_swp, c_clk, c_ah, c_dn);
	end
`endif
endmodule
`default_nettype wire
