// ta_fifo.sv: the FIFO between the tile accelerator's input and the list builder (aw2d_lb.sv), deep enough for a whole
// picture's words. The list builder is slower than the games' bursts: a fight of The Rumble Fish sends 50,000 to
// 70,000 words a picture and the list builder needs most of a field for them, Demolish Fist 150,000. With 4,096 words
// in block memory the games stood still behind it a third of the time (a debug build counting the stores' waits by
// cause, 2026-12-09: 240,000 to 435,000 clocks of a field's 1,351,000, all of them "the FIFO is full").
//
// Three parts, in order:
//   the front  2^FB words in block memory, written a word a clock (w, while room);
//   the ring   in DDR3 (2^RB bursts of 2^LB beats, two words a beat, at BASE), through a master of the arbiter;
//   the back   2^BB words in block memory, read by the list builder (ta_valid / ta_ready / ta_data, the word in a
//              register as the list builder's decode of it is deep).
// While the ring is empty the words go from the front to the back, one a clock. When the back is full and the front
// half full, the front's words go to the ring, a burst at a time, and from then on every word does, until the ring is empty
// again (the order is the ring's): the front's last few words then wait for that and go straight on. A burst is read
// back when the back has room for all of it. One thing at a time at the arbiter (a write burst, or a read and its
// beats). The master is shared: a burst starts only under `grant`, and `active` tells the other user to wait.
//
// Both block memories are two lanes of 32 bits (even and odd words), so that a beat's two words are written or read in
// one clock wherever the last single word ended.
`default_nettype none
module ta_fifo #(
	parameter int FB = 10,
	parameter int BB = 9,
	parameter int RB = 15,
	parameter int LB = 3,                   // a burst is 2^LB beats (each one waits for the reads in flight: few, long ones)
	parameter int AW = 26,
	parameter logic [AW-1:0] BASE = '0
) (
	input  logic          clk,
	input  logic          rst,
	input  logic          w,                // a word (only while room)
	input  logic [31:0]   w_data,
	output logic          room,
	output logic          ta_valid,
	input  logic          ta_ready,
	output logic [31:0]   ta_data,
	output logic          empty,            // no word anywhere, the list builder's register included
	output logic          active,
	input  logic          grant,
	output logic          m_rd,
	output logic          m_we,
	output logic [AW-1:0] m_addr,
	output logic [7:0]    m_burst,
	output logic [63:0]   m_wdata,
	input  logic          m_busy,
	input  logic          m_rvalid,
	input  logic [63:0]   m_rdata
);
	localparam int SPILL = 1 << (FB - 1);   // words in the front from which they go to the ring
	localparam int BW = 2 << LB;            // words a burst

	// ---------------------------------------------------------------- the front
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] f0 [0:(1 << (FB - 1)) - 1];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] f1 [0:(1 << (FB - 1)) - 1];
	logic [FB-1:0] fwp, frp;
	logic [FB:0]   fn;                      // words in it
	logic [31:0]   fq0, fq1;
	logic          fpar;                    // the parity of the word the last read started at
	logic          f_rd1, f_rd2;            // this clock: a word is read out (for the back), a pair (for the ring)
	logic          f_nx;                    // the ring's pair is taken this clock: read the next one
	wire  [31:0]   fa = fpar ? fq1 : fq0;   // the read's first word, its second
	wire  [31:0]   fb = fpar ? fq0 : fq1;
	wire  [FB-1:0] fra = f_nx ? frp + FB'(2) : frp;
	wire  [FB-1:0] fra1 = fra + 1'd1;
	always_ff @(posedge clk)
	begin
		if (w && !fwp[0]) f0[fwp[FB-1:1]] <= w_data;
		if (w && fwp[0])  f1[fwp[FB-1:1]] <= w_data;
		if (f_rd1 || f_rd2)
		begin
			fq0 <= f0[fra1[FB-1:1]];        // (word fra if it is even, else word fra + 1)
			fq1 <= f1[fra[FB-1:1]];
			fpar <= fra[0];
		end
	end
	assign room = fn < (FB+1)'((1 << FB) - 2);

	// ---------------------------------------------------------------- the back
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] b0 [0:(1 << (BB - 1)) - 1];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] b1 [0:(1 << (BB - 1)) - 1];
	logic [BB-1:0] bwp, brp;
	logic [BB:0]   bn;                      // words in it
	logic [BB:0]   bres;                    // words on their way into it
	logic          b_w1, b_w2;              // this clock: a word is written (the front's), a pair (a beat of the ring's)
	logic [31:0]   bq0, bq1;
	logic          bpar;
	logic          tf_mv, tf_qv;            // the back's read word, the list builder's register hold a word
	wire  [31:0]   tf_mq = bpar ? bq1 : bq0;
	wire           tf_mt = tf_mv && (!tf_qv || ta_ready);
	wire           tf_rd = (bn != '0) && (!tf_mv || tf_mt);
	wire  [BB-1:0] bwp1 = bwp + 1'd1;
	// a single word is the front's; a pair's first word goes to the lane of the write pointer's parity
	wire  [31:0]   bw_a = b_w1 ? fa : m_rdata[31:0];
	wire  [31:0]   bw_b = m_rdata[63:32];
	always_ff @(posedge clk)
	begin
		if ((b_w1 && !bwp[0]) || b_w2) b0[bwp1[BB-1:1]] <= bwp[0] ? bw_b : bw_a;
		if ((b_w1 && bwp[0]) || b_w2)  b1[bwp[BB-1:1]]  <= bwp[0] ? bw_a : bw_b;
		if (tf_rd)
		begin
			bq0 <= b0[brp[BB-1:1]];
			bq1 <= b1[brp[BB-1:1]];
			bpar <= brp[0];
		end
		if (tf_mt) ta_data <= tf_mq;
		tf_mv <= tf_rd || (tf_mv && !tf_mt);
		tf_qv <= tf_mt || (tf_qv && !ta_ready);
		if (rst) begin tf_mv <= 1'b0; tf_qv <= 1'b0; end
	end
	assign ta_valid = tf_qv;

	// ---------------------------------------------------------------- the ring and the sequencer
	typedef enum logic [2:0] { S_IDLE, S_WF, S_WH, S_RQ, S_RW } st_t;
	st_t           st;
	logic [RB-1:0] rwp, rrp;                // bursts
	logic [RB:0]   rn;
	logic [LB-1:0] bc;                      // a burst's beats done
	logic          byp_v;                   // a word read from the front for the back lands this clock
	wire  [BB+1:0] b_used = {1'b0, bn} + {1'b0, bres};
	wire           b_room1 = b_used < (BB+2)'((1 << BB) - 1);
	wire           b_room16 = b_used <= (BB+2)'((1 << BB) - BW);
	wire           ring_mt = rn == '0;
	wire           ring_full = rn[RB];
	wire           can_rd = !ring_mt && b_room16;
	wire           can_wr = (fn >= (FB+1)'(BW)) && !ring_full && (!ring_mt || fn >= (FB+1)'(SPILL));
	// the back about to run dry: its burst first
	wire           pref_rd = b_used < (BB+2)'(2 * BW);
	wire           go_byp = st == S_IDLE && ring_mt && fn != '0 && b_room1;
	wire           go_rd = st == S_IDLE && grant && can_rd && (pref_rd || !can_wr);
	wire           go_wr = st == S_IDLE && grant && !go_byp && !go_rd && can_wr;
	assign f_rd1 = go_byp;
	assign f_rd2 = st == S_WF || st == S_WH;
	assign f_nx = st == S_WH && !m_busy;
	assign b_w1 = byp_v;
	assign b_w2 = st == S_RW && m_rvalid;
	assign active = st != S_IDLE;
	assign m_rd = st == S_RQ;
	assign m_we = st == S_WH;
	assign m_addr = BASE + AW'({(st == S_RQ) ? rrp : rwp, LB'(0)});
	assign m_burst = 8'(1 << LB);
	assign m_wdata = {fb, fa};
	assign empty = fn == '0 && ring_mt && st == S_IDLE && !byp_v && bn == '0 && bres == '0 && !tf_mv && !tf_qv;

	always_ff @(posedge clk)
	begin
		byp_v <= go_byp;
		if (w) fwp <= fwp + 1'd1;
		fn <= fn + (FB+1)'(w) - (FB+1)'(go_byp) - ((st == S_WH && !m_busy) ? (FB+1)'(2) : '0);
		if (go_byp) frp <= frp + 1'd1;
		if (b_w1) bwp <= bwp + 1'd1;
		if (b_w2) bwp <= bwp + BB'(2);
		if (tf_rd) brp <= brp + 1'd1;
		bn <= bn + (BB+1)'(b_w1) + (b_w2 ? (BB+1)'(2) : '0) - (BB+1)'(tf_rd);
		bres <= bres + (BB+1)'(go_byp) - (BB+1)'(b_w1) + ((st == S_RQ && !m_busy) ? (BB+1)'(BW) : '0) - (b_w2 ? (BB+1)'(2) : '0);
		case (st)
			S_IDLE:
				if (go_rd) st <= S_RQ;
				else if (go_wr) begin bc <= '0; st <= S_WF; end
			// a burst for the ring: a pair of the front's words a beat (the first read in S_WF, the next as one is taken)
			S_WF: st <= S_WH;
			S_WH:
				if (!m_busy)
				begin
					frp <= frp + FB'(2);
					bc <= bc + 1'd1;
					if (&bc) begin rwp <= rwp + 1'd1; rn <= rn + 1'd1; st <= S_IDLE; end
				end
			// a burst back from the ring
			S_RQ:
				if (!m_busy) begin rrp <= rrp + 1'd1; rn <= rn - 1'd1; bc <= '0; st <= S_RW; end
			S_RW:
				if (m_rvalid)
				begin
					bc <= bc + 1'd1;
					if (&bc) st <= S_IDLE;
				end
			default: st <= S_IDLE;
		endcase
		if (rst)
		begin
			st <= S_IDLE; fwp <= '0; frp <= '0; fn <= '0; bwp <= '0; brp <= '0; bn <= '0; bres <= '0;
			rwp <= '0; rrp <= '0; rn <= '0; byp_v <= 1'b0;
		end
	end
endmodule
`default_nettype wire
