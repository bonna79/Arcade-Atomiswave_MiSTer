// aica_sdram.sv: sound RAM (2 MB) in the MiSTer's SDRAM module (16 bits wide; bank 0's first 2 MB of any of the
// modules), on the system's clock (81 MHz), for the AICA's voices, its ARM and the SH-4's side (the CPU's bus and the
// G2 DMA). With sound RAM in DDR3 the voices and the ARM each needed a cache in front of it (aica_wcache.sv, the ARM's
// data cache: a DDR3 read queues behind the renderer's bursts); here every access is the same few clocks, so they
// read the chip itself.
//
// An access: ACTIVE, T_RCD clocks later one READ or WRITE a clock for each of its 1, 2 or 4 halfwords (burst length
// 1; all in one row: a row is 512 halfwords and the accesses are aligned), then PRECHARGE (past tRAS, a clock after
// the last READ, T_WR after the last WRITE) and T_RP to the next ACTIVE: 6 clocks from one ACTIVE to the next for one
// or two halfwords read, 8 for four (7 and 9 written). A halfword read is in RDCAP + 1 clocks after its READ: a
// voice's word 7 clocks after its ACTIVE (6 before the output stage, below). Halfword h of sound RAM is row h[19:9],
// column h[8:0].
//
// The clients, in this order when the chip is free:
//   the voices   (v_*) a byte or the aligned 16-bit word at byte address v_addr; v_req is held until v_ack (which it
//                may outlast by a clock, as aica_vstep.sv's does).
//   the ARM      (a_*) the aligned 32-bit word at a_addr, read or written with byte enables, or (a_n4) the 64-bit
//                word there, read: a beat of its instruction cache's line. a_req held until a_ack.
//   two beat ports (p_*) as aw2d_ddrarb.sv's masters: 64-bit beats at a 64-bit word address (sound RAM's word, 0 to
//                256K-1), bursts of p_burst beats; a read is taken while p_busy is low and its beats come back in
//                order on p_rvalid / p_rdata; a write's beats are taken one at a time while p_busy is low, the address
//                with the first. One burst at a time, port 0 first; every beat is an access of its own, so the voices
//                and the ARM come between a burst's beats. p_flush (the master is held in reset) ends a write burst's
//                beats not yet given; p_quiet: nothing of the master's is in flight.
// For HOLD clocks after a voice's word is in, only a voice's access starts: its next read comes a clock or two after
// the last, and would otherwise wait for an access of the ARM's started in between.
//
// A voice's access reads the halfword after its own too (the same row, the same 6 clocks; not past the row's end),
// and both are kept until the next access of the voices or any write starts: a voice reads the sample at its
// position and then the next one, so its second read (and an ADPCM voice's next nibbles) is mostly answered from
// here in a clock, with no access. Without it 48 voices at two reads each just fit the sample's 1,837 clocks.
//
// Byte masks: the MiSTer boards' convention, DQML/DQMH driven from A11/A12 (the top level): A12:A11 carry a written
// halfword's mask with its WRITE and are 0 otherwise (the rows have 11 bits here). The chip's clock is this clock
// inverted (the top level's altddio_out): commands and write data have half a clock to set up. The timing, the
// initialisation and the refresh are sdram_main.sv's (the main RAM experiment, run on the board at 81 MHz).
`default_nettype none
module aica_sdram #(
	parameter int RDCAP     = 4,        // clocks from a READ on the pins' registers to its data in the pins' input register,
	                                    // plus one for the output stage below (3 at 81 MHz on the board, 2026-12-21)
	parameter int T_RCD     = 2,        // clocks (12.3 ns at 81 MHz)
	parameter int T_RP      = 2,
	parameter int T_RC      = 6,
	parameter int T_RAS     = 4,
	parameter int T_WR      = 2,
	parameter int T_RFC     = 7,
	parameter int T_MRD     = 2,
	parameter int REF_INT   = 600,      // clocks from one refresh to the next (8192 in 64 ms: 632 at 81 MHz)
	parameter int INIT_WAIT = 20000,    // clocks after reset before the first command (over 100 us)
	parameter int HOLD      = 3
) (
	input  logic        clk,
	input  logic        rst,

	input  logic        v_req,
	input  logic [20:0] v_addr,
	input  logic        v_byte,
	output logic        v_ack,
	output logic [15:0] v_data,

	input  logic        a_req,
	input  logic        a_we,
	input  logic        a_n4,
	input  logic [20:2] a_addr,
	input  logic [31:0] a_wdata,
	input  logic [3:0]  a_be,
	output logic        a_ack,
	output logic [63:0] a_rdata,        // (a 32-bit read's word in the low half)

	input  logic [1:0]        p_rd,
	input  logic [1:0]        p_we,
	input  logic [1:0][17:0]  p_addr,
	input  logic [1:0][7:0]   p_burst,
	input  logic [1:0][63:0]  p_wdata,
	input  logic [1:0][7:0]   p_be,
	output logic [1:0]        p_busy,
	output logic [1:0]        p_rvalid,
	output logic [63:0]       p_rdata,
	input  logic [1:0]        p_flush,
	output logic [1:0]        p_quiet,
	output logic              ready,    // initialised

	output logic [12:0] sd_a,
	output logic [1:0]  sd_ba,
	output logic [3:0]  sd_cmd,         // {nCS, nRAS, nCAS, nWE}
	output logic [15:0] sd_dq_o,
	output logic        sd_dq_oe,
	input  logic [15:0] sd_dq_i,
	output logic [3:0]  dbg             // a debug build's counters: an access of the voices, the ARM, a beat port started;
	                                    // [3] a voice's read answered from the kept pair
);
	localparam logic [3:0] C_NOP = 4'b0111, C_ACT = 4'b0011, C_RD = 4'b0101, C_WR = 4'b0100, C_PRE = 4'b0010,
	                       C_REF = 4'b0001, C_MRS = 4'b0000;
	// The output stage (2026-12-21): the command, address, bank and write data are registered here (q_*) and a clock
	// later in the pins' registers (sd_*: the framework puts them in the I/O cells, FAST_OUTPUT_REGISTER). Before,
	// the choice of what starts (the voices' kept-pair compare, go_v/go_a/go_p, the row mux) ended in the pins'
	// registers across the chip: 4.5 to 4.7 ns of the 81 MHz period were the route alone (rd_addr / k_hw -> sd_a,
	// -0.36 to -0.56 ns in 5 seeds of 13 of c9b1ccc). Everything on the pins comes a clock later, together, so the
	// chip sees the same sequence; a read's data come a clock later to dq_r, hence RDCAP 3 -> 4 (an access is a
	// clock longer for its client: a voice's word 7 clocks after its ACTIVE instead of 6).
	logic [12:0] q_a;
	logic [1:0]  q_ba;
	logic [3:0]  q_cmd;
	logic [15:0] q_dq_o;
	logic        q_dq_oe;
	always_ff @(posedge clk)
	begin
		sd_cmd <= q_cmd; sd_a <= q_a; sd_ba <= q_ba; sd_dq_o <= q_dq_o; sd_dq_oe <= q_dq_oe;
		if (rst) begin sd_cmd <= C_NOP; sd_a <= '0; sd_ba <= '0; sd_dq_oe <= 1'b0; end
	end
	// single-location writes, CAS latency 2, sequential, burst length 1
	localparam logic [12:0] MODE = 13'b000_1_00_010_0_000;
	localparam logic [1:0] W_V = 2'd0, W_A = 2'd1, W_P = 2'd2;

	typedef enum logic [3:0] { S_RST, S_IPRE, S_IREF, S_IMRS, S_IDLE, S_X, S_RFW } st_t;
	st_t st;
	logic [14:0] wc;                    // a wait's clocks left
	logic [3:0]  irefs;                 // initialisation's refreshes left
	logic [9:0]  ref_c;
	logic        ref_due;

	// the access
	logic [3:0]  c;                     // clocks since its ACTIVE
	logic [3:0]  c_pre, c_end;          // its PRECHARGE's clock; the clock the next ACTIVE may be issued
	logic [1:0]  x_who;
	logic        x_write;
	logic [2:0]  x_n, x_i;              // halfwords, issued
	logic [8:0]  x_col;
	logic [63:0] wsh;                   // a write's halfwords still to drive
	logic [7:0]  wsm;                   // their byte enables
	logic        v_b, v_odd, a_4;       // the voice's access is a byte's (the odd one); the ARM's is a 64-bit read
	logic        v_fly, a_fly;          // the voice's read, the ARM's, is on its way: its request is not a new one
	logic [3:0]  hold;

	// a read's halfwords on their way: a token per READ
	localparam int TL = RDCAP + 1;
	logic [TL-1:0]      tk_v, tk_last, tk_first;
	logic [TL-1:0][1:0] tk_who;
	logic [15:0]        dq_r;           // the pins' input register
	logic [47:0]        sh;             // the access's earlier halfwords

	// the voices' last access's two halfwords
	logic [19:0] k_hw, k_hw1;           // the first one's place, and the second's (kept: no adder in the compare,
	                                    // which heads the system clock's path to the ACTIVE's address)
	logic [1:0]  k_v;
	logic [15:0] k_d0, k_d1;
	logic        k_pend;                // the second is on its way (and nothing was written since its access started)
	wire         k_h0 = k_v[0] && v_addr[20:1] == k_hw;
	wire         k_h1 = k_v[1] && v_addr[20:1] == k_hw1;
	wire         k_hit = v_req && !v_fly && !v_ack && (k_h0 || k_h1);
	wire [15:0]  k_d = k_h0 ? k_d0 : k_d1;

	// the beat ports' burst
	logic        bt_act, bt_write, bt_port;
	logic [17:0] bt_a;                  // the next beat to issue
	logic [7:0]  bt_n, bt_i, bt_tk, bt_dl;   // beats; issued; a write's taken; a read's delivered
	logic        wb_v;                  // a write beat taken, not yet issued
	logic [63:0] wb_d;
	logic [7:0]  wb_be;

	// the port whose burst is taken next: the first asking
	wire         g_port = !(p_rd[0] || p_we[0]);
	wire         g_any  = |(p_rd | p_we);
	wire         bt_start = ready && !bt_act && g_any;
	// a write's next beat is taken while the buffer is free
	wire         bt_more = bt_act && bt_write && (bt_tk != bt_n) && !wb_v;
	always_comb
	begin
		p_busy = 2'b11;
		if (bt_start) p_busy[g_port] = 1'b0;
		else if (bt_more && p_we[bt_port] && !p_flush[bt_port]) p_busy[bt_port] = 1'b0;
		p_quiet = 2'b11;
		if (bt_act) p_quiet[bt_port] = 1'b0;
	end
	// a beat to issue
	wire         bt_go = bt_act && (bt_write ? wb_v : (bt_i != bt_n));

	// what starts when the chip is free
	// (the chip may be free in the clock an answer is registered: the request is still up then, and in the next)
	wire         ask_v = v_req && !v_fly && !v_ack && !k_hit && !k_pend;
	wire         ask_a = a_req && !a_fly && !a_ack;
	wire         go_v = ask_v;
	wire         go_a = !ask_v && (hold == 4'd0) && ask_a;
	wire         go_p = !ask_v && (hold == 4'd0) && !ask_a && bt_go;
	logic [19:0] s_hw;                  // the access's first halfword
	logic [2:0]  s_n;
	logic        s_write;
	always_comb
	begin
		if (go_v)      begin s_hw = v_addr[20:1];           s_n = (&v_addr[9:1]) ? 3'd1 : 3'd2; s_write = 1'b0; end
		else if (go_a) begin s_hw = {a_addr[20:2], 1'b0};   s_n = a_n4 ? 3'd4 : 3'd2;   s_write = a_we; end
		else           begin s_hw = {bt_a, 2'b00};          s_n = 3'd4;                 s_write = bt_write; end
	end
	// the PRECHARGE's clock: past tRAS, a clock after the last READ, T_WR after the last WRITE
	function automatic logic [3:0] pre_at(input logic [2:0] n, input logic w);
		logic [3:0] p;
		p = 4'(T_RCD - 1) + 4'(n) + (w ? 4'(T_WR) : 4'd1);
		return (p < 4'(T_RAS)) ? 4'(T_RAS) : p;
	endfunction
	function automatic logic [3:0] end_at(input logic [2:0] n, input logic w);
		logic [3:0] e;
		e = pre_at(n, w) + 4'(T_RP);
		return (e < 4'(T_RC)) ? 4'(T_RC) : e;
	endfunction

	always_ff @(posedge clk)
	begin
		// defaults: a NOP, the data pins released
		q_cmd <= C_NOP;
		q_a <= '0;
		q_ba <= '0;
		q_dq_oe <= 1'b0;
		v_ack <= 1'b0;
		a_ack <= 1'b0;
		p_rvalid <= '0;
		dbg <= '0;

		if (wc != 15'd0) wc <= wc - 15'd1;
		if (ref_c == 10'd0) begin ref_c <= 10'(REF_INT - 1); ref_due <= 1'b1; end
		else ref_c <= ref_c - 10'd1;
		if (hold != 4'd0) hold <= hold - 4'd1;

		// a read's halfwords
		dq_r <= sd_dq_i;
		tk_v <= {tk_v[TL-2:0], 1'b0};
		tk_last <= {tk_last[TL-2:0], 1'b0};
		tk_first <= {tk_first[TL-2:0], 1'b0};
		tk_who <= {tk_who[TL-2:0], 2'd0};
		// a voice's read from the kept pair
		if (k_hit)
		begin
			v_data <= v_byte ? {8'd0, v_addr[0] ? k_d[15:8] : k_d[7:0]} : k_d;
			v_ack <= 1'b1;
			dbg[3] <= 1'b1;
		end
		if (tk_v[RDCAP])
		begin
			sh <= {dq_r, sh[47:16]};
			if (tk_who[RDCAP] == W_V)
			begin
				// the voice's halfword, then the one after it
				if (tk_first[RDCAP])
				begin
					v_data <= v_b ? {8'd0, v_odd ? dq_r[15:8] : dq_r[7:0]} : dq_r; v_ack <= 1'b1; v_fly <= 1'b0;
					k_d0 <= dq_r; k_v[0] <= 1'b1;
				end
				else begin k_d1 <= dq_r; k_v[1] <= k_pend; k_pend <= 1'b0; end
			end
			else if (tk_last[RDCAP])
				case (tk_who[RDCAP])
					W_A: begin a_rdata <= a_4 ? {dq_r, sh} : {32'd0, dq_r, sh[47:32]}; a_ack <= 1'b1; a_fly <= 1'b0; end
					default:
					begin
						p_rdata <= {dq_r, sh};
						p_rvalid[bt_port] <= 1'b1;
						bt_dl <= bt_dl + 8'd1;
						if (bt_dl + 8'd1 == bt_n) bt_act <= 1'b0;
					end
				endcase
		end

		// the beat ports: a burst taken, a write's further beats
		if (bt_start)
		begin
			bt_act <= 1'b1; bt_port <= g_port; bt_write <= p_we[g_port];
			bt_a <= p_addr[g_port]; bt_n <= p_burst[g_port];
			bt_i <= 8'd0; bt_dl <= 8'd0; bt_tk <= 8'd0;
			if (p_we[g_port])
			begin
				wb_v <= 1'b1; wb_d <= p_wdata[g_port]; wb_be <= p_be[g_port]; bt_tk <= 8'd1;
			end
		end
		else if (bt_more)
		begin
			if (p_flush[bt_port]) bt_n <= bt_tk;                // the beats not given are not written
			else if (p_we[bt_port])
			begin
				wb_v <= 1'b1; wb_d <= p_wdata[bt_port]; wb_be <= p_be[bt_port]; bt_tk <= bt_tk + 8'd1;
			end
		end
		if (bt_act && bt_write && bt_tk == bt_n && bt_i == bt_n) bt_act <= 1'b0;

		case (st)
			S_RST:      // the chip's power-up wait, NOPs
				if (wc == 15'd0) begin q_cmd <= C_PRE; q_a[10] <= 1'b1; wc <= 15'(T_RP - 1); st <= S_IPRE; end
			S_IPRE:
				if (wc == 15'd0) begin q_cmd <= C_REF; wc <= 15'(T_RFC - 1); irefs <= 4'd7; st <= S_IREF; end
			S_IREF:
				if (wc == 15'd0)
				begin
					if (irefs != 4'd0) begin q_cmd <= C_REF; wc <= 15'(T_RFC - 1); irefs <= irefs - 4'd1; end
					else begin q_cmd <= C_MRS; q_a <= MODE; wc <= 15'(T_MRD - 1); st <= S_IMRS; end
				end
			S_IMRS:
				if (wc == 15'd0) begin ready <= 1'b1; ref_due <= 1'b0; ref_c <= 10'(REF_INT - 1); st <= S_IDLE; end
			S_IDLE:     // no row is open here, and the last PRECHARGE's T_RP is over
				if (ref_due)
				begin
					q_cmd <= C_REF; ref_due <= 1'b0; wc <= 15'(T_RFC - 1); st <= S_RFW;
				end
				else if (go_v || go_a || go_p)
				begin
					q_cmd <= C_ACT;
					q_a <= {2'b00, s_hw[19:9]};
					x_col <= s_hw[8:0];
					x_n <= s_n; x_i <= 3'd0; x_write <= s_write;
					c <= 4'd1; c_pre <= pre_at(s_n, s_write); c_end <= end_at(s_n, s_write);
					// the kept pair: the new access's, and gone with anything written
					if (go_v) begin k_v <= 2'b00; k_hw <= v_addr[20:1]; k_hw1 <= v_addr[20:1] + 20'd1; k_pend <= !(&v_addr[9:1]); end
					else if (s_write) begin k_v <= 2'b00; k_pend <= 1'b0; end
					if (go_v)
					begin
						x_who <= W_V; v_b <= v_byte; v_odd <= v_addr[0]; v_fly <= 1'b1;
						hold <= 4'(RDCAP + T_RCD + 1 + HOLD);
						dbg[0] <= 1'b1;
					end
					else if (go_a)
					begin
						x_who <= W_A; a_4 <= a_n4;
						wsh <= {32'd0, a_wdata}; wsm <= {4'd0, a_be};
						a_ack <= a_we;                           // (written before anything after it is read)
						a_fly <= !a_we;
						dbg[1] <= 1'b1;
					end
					else
					begin
						x_who <= W_P;
						wsh <= wb_d; wsm <= wb_be;
						if (bt_write) wb_v <= 1'b0;
						bt_a <= bt_a + 18'd1; bt_i <= bt_i + 8'd1;
						dbg[2] <= 1'b1;
					end
					st <= S_X;
				end
			S_X:
			begin
				c <= c + 4'd1;
				if (c >= 4'(T_RCD) && x_i != x_n)
				begin
					q_cmd <= x_write ? C_WR : C_RD;
					q_a[8:0] <= x_col;
					x_col <= x_col + 9'd1;
					x_i <= x_i + 3'd1;
					if (x_write)
					begin
						q_dq_o <= wsh[15:0];
						q_dq_oe <= 1'b1;
						q_a[12:11] <= ~wsm[1:0];
						wsh <= {16'd0, wsh[63:16]};
						wsm <= {2'd0, wsm[7:2]};
					end
					else
					begin
						tk_v[0] <= 1'b1;
						tk_last[0] <= (x_i + 3'd1 == x_n);
						tk_first[0] <= (x_i == 3'd0);
						tk_who[0] <= x_who;
					end
				end
				if (c == c_pre) q_cmd <= C_PRE;                // (bank 0 alone: A10 low)
				if (c + 4'd1 == c_end) st <= S_IDLE;
			end
			S_RFW:
				if (wc == 15'd0) st <= S_IDLE;
			default: st <= S_RST;
		endcase

		if (rst)
		begin
			st <= S_RST; wc <= 15'(INIT_WAIT); ready <= 1'b0; ref_due <= 1'b0; ref_c <= 10'(REF_INT - 1);
			q_dq_oe <= 1'b0; tk_v <= '0; p_rvalid <= '0; v_ack <= 1'b0; a_ack <= 1'b0;
			bt_act <= 1'b0; wb_v <= 1'b0; hold <= '0; q_cmd <= C_NOP; q_a <= '0; v_fly <= 1'b0; a_fly <= 1'b0;
			k_v <= 2'b00; k_pend <= 1'b0;
		end
	end
endmodule
`default_nettype wire
