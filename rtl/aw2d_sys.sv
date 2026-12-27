// aw2d_sys.sv: the 2D renderer's frame player. A frame image (tools/aw2d_player/mkimg.py: a captured frame's polygon
// stream, palette and video memory) lies in DDR3; the player reads its header and palette, has the list builder turn its
// polygon stream into tile lists, and then has the tile core draw it again and again, a field at every vertical blank,
// into a frame buffer that the scan-out shows at 480i or 240p. Nothing of the game runs: this tests the renderer, its
// memory and its video on the board.
//
// DDR3 (word addresses of 64 bits, from byte 0x30000000):
//   0x000000  the image: header (byte 0), palette (byte 0x1000, 1024 x 32 bits), polygon stream (byte 0x2000, 32-bit
//             words), video memory (byte 0x100000, 8 MB)
//   0x200000  the frame buffer: 480 rows of 512 beats
//   0x400000  the tile lists (headers, entries, records: the list builder's layout)
// Image header: [31:0] "AWP1", [63:32] stream words; [95:64] background ARGB, [127:96] background depth;
// [129:128] PAL_RAM_CTRL.
//
// DDR3 masters: 0 scan-out, 1 frame-buffer writes, 2 texture reads, 3 tile lists (the list builder writes them, the tile
// core reads them), 4 the image (streamed download writes; header, palette and stream reads).
//
// Fields: in 480i the field just shown is drawn again during the next one (its rows are not shown then), so it is ready
// when it comes round; in 240p the even lines are drawn into one row parity while the other is shown, and the two swap
// at a vertical blank once the drawing is done. A field that is not done by the next vertical blank counts as late.
//
// 480i flicker filter (filt): the games set Holly's vertical filter (SCALER_CTL 0x401, Y_COEFF 0x8040: each line a
// quarter of the line above, half itself, a quarter of the line below), so on the board a one-line detail is spread
// over both fields and does not flicker at 30 Hz. The scan-out applies it (aw2d_scanout.sv): each line shown is blended
// from three rows of the frame buffer. The rows above and below belong to the other field, drawn during the field
// before: for a still frame that is the board's picture exactly.
`default_nettype none
module aw2d_sys (
	input  logic        clk,
	input  logic        rst,                // the arbiter and the scan-out (the PLL)
	input  logic        hold,               // the player: while loading
	input  logic        go,                 // the image is in DDR3 (level)
	input  logic        p240,
	input  logic        swap,
	input  logic        filt,               // 480i flicker filter

	// streamed download: the image's bytes in order (when not fast loaded straight into DDR3)
	input  logic        dl_wr,
	input  logic [26:0] dl_addr,
	input  logic [7:0]  dl_data,
	output logic        dl_wait,
	input  logic        dl_active,

	output logic        ce_pix,
	output logic        hblank,
	output logic        vblank,
	output logic        hsync,
	output logic        vsync,
	output logic        field,
	output logic [23:0] rgb,

	output logic [159:0] dbg,

	input  logic        ddr_busy,
	output logic [7:0]  ddr_burst,
	output logic [28:0] ddr_addr,
	input  logic [63:0] ddr_dout,
	input  logic        ddr_dout_ready,
	output logic        ddr_rd,
	output logic [63:0] ddr_din,
	output logic [7:0]  ddr_be,
	output logic        ddr_we
);
	localparam logic [24:0] IMG = 25'h000_0000, PALW = 25'h000_0200, STRW = 25'h000_0400, TEXW = 25'h002_0000;
	localparam logic [24:0] FB = 25'h020_0000, LST = 25'h040_0000;

	localparam int N = 5;
	logic [N-1:0]       m_rd, m_we, m_busy, m_rvalid, quiet, flush;
	logic [N-1:0][24:0] m_addr;
	logic [N-1:0][7:0]  m_burst, m_be;
	logic [N-1:0][63:0] m_wdata;
	logic [63:0]        m_rdata;
	logic [15:0]        arb_dbg;

	// ---------------------------------------------------------------- the player's state
	typedef enum logic [3:0] { K_WAIT, K_HDR, K_HDRW, K_PAL, K_PALW, K_PALH, K_LB, K_LBW, K_RUN, K_BAD } kst_t;
	kst_t        kst;
	logic [31:0] n_words, bg_argb, bg_depth;
	logic [1:0]  pal_ctrl;
	logic        built_p240;            // the lists were built for this mode
	logic [9:0]  pi;                    // palette beat
	logic [63:0] pbeat;
	logic        pal_we;
	logic [9:0]  pal_waddr;
	logic [31:0] pal_wdata;

	// ---------------------------------------------------------------- list builder and its stream
	logic        lb_start, lb_finish, lb_done, ta_valid, ta_ready;
	logic [31:0] ta_data;
	logic        lw_valid, lw_ready;
	logic [23:0] lw_addr;
	logic [63:0] lw_data;
	logic [15:0] lb_dropped;
	aw2d_lb u_lb (
		.clk, .rst(hold), .start(lb_start), .p240(built_p240), .hdr_base(24'd0), .ent_base(24'd512),
		.rec_base(24'd512 + 24'd460800), .rec_end(24'hFFFFFF),
		.ta_valid, .ta_ready, .ta_data, .finish(lb_finish), .done(lb_done),
		.lw_valid, .lw_addr, .lw_data, .lw_ready, .lw_ent(), .dropped(lb_dropped)
	);
	// the stream: bursts of 64 beats into a FIFO of 128 beats, two words a beat (the low one first)
	(* ramstyle = "M10K" *) logic [63:0] sf [0:127];
	logic [7:0]  sf_wp, sf_wpd, sf_rp;  // sf_wpd: beats written a clock ago (the head's read sees them)
	logic [7:0]  sf_ask;                // beats asked for and not yet arrived
	logic [20:0] s_beats;               // beats of the stream asked for
	logic [20:0] s_words;               // words handed to the list builder
	logic        s_hi;                  // the next word is the beat's high half
	logic        s_rd;
	logic [63:0] sf_q;
	wire  [20:0] s_total = (n_words[20:0] + 21'd1) >> 1;
	wire  [7:0]  sf_n = sf_wp - sf_rp;
	wire  [7:0]  sf_av = sf_wpd - sf_rp;
	wire         sf_take = ta_valid && ta_ready && s_hi;
	wire  [7:0]  sf_rp_n = sf_rp + 8'(sf_take);
	always_ff @(posedge clk) begin
		sf_q <= sf[sf_rp_n[6:0]];
		sf_wpd <= sf_wp;
		if (m_rvalid[4] && kst == K_LBW) begin sf[sf_wp[6:0]] <= m_rdata; end
	end
	// not in the clock of lb_start: sf_wpd still holds the last picture's write pointer then, and a list builder just
	// out of reset is ready before the start reaches it (a second image's first word was taken from the old FIFO and
	// the stream ran a word out of step, 20261123)
	assign ta_valid = (kst == K_LBW) && !lb_start && (sf_av != 8'd0) && (s_words != n_words[20:0]);
	assign ta_data  = s_hi ? sf_q[63:32] : sf_q[31:0];

	// ---------------------------------------------------------------- the tile core
	logic        c_start, c_field, c_busy;
	logic        lm_req, lm_ack, lm_valid;
	logic [23:0] lm_addr;
	logic [7:0]  lm_len;
	logic        tx_req, tx_ack, tx_valid;
	logic [19:0] tx_addr;
	logic [8:0]  tx_beats;
	logic        fb_valid, fb_ready;
	logic [9:0]  fb_x;
	logic [8:0]  fb_y;
	logic [23:0] fb_rgb;
	aw2d_core u_core (
		.clk, .rst(hold), .start(c_start), .field(c_field), .hdr_base(24'd0), .bg_argb, .bg_depth, .presort(1'b0), .busy(c_busy),
		.lm_req, .lm_addr, .lm_len, .lm_ack, .lm_valid, .lm_data(m_rdata),
		.pal_ctrl, .pal_we, .pal_waddr, .pal_wdata, .fog_we(1'b0), .fog_waddr(8'd0), .fog_wdata(24'd0),   // (no fog)
		.tx_req, .tx_addr, .tx_beats, .tx_ack, .tx_valid, .tx_data(m_rdata),
		.fb_valid, .fb_ready, .fb_x, .fb_y, .fb_rgb
	);

	// ---------------------------------------------------------------- frame buffer, scan-out
	logic        wpar, dpar;            // 240p: the row parity drawn into, shown
	logic        fbw_idle, vbl_start, fld, sc_late, sc_flt;
	aw2d_fbw u_fbw (
		.clk, .rst(hold), .fb_base(FB), .in_valid(fb_valid), .in_x(fb_x),
		.in_row(built_p240 ? {fb_y[8:1], wpar} : {1'b0, fb_y}), .in_rgb(fb_rgb), .ready(fb_ready), .idle(fbw_idle),
		.mem_we(m_we[1]), .mem_addr(m_addr[1]), .mem_burst(m_burst[1]), .mem_wdata(m_wdata[1]), .mem_busy(m_busy[1])
	);
	assign m_rd[1] = 1'b0;
	assign m_be[1] = 8'hff;

	aw2d_scanout u_scan (
		.clk, .rst, .fb_base(FB), .p240(built_p240), .swap, .filt, .flip(1'b0), .dpar, .vbl_start, .fld, .late(sc_late), .flt(sc_flt),
		.ce_pix, .hblank, .vblank, .hsync, .vsync, .field, .rgb,
		.mem_rd(m_rd[0]), .mem_addr(m_addr[0]), .mem_burst(m_burst[0]), .mem_busy(m_busy[0]), .mem_rvalid(m_rvalid[0]),
		.mem_rdata(m_rdata)
	);
	assign m_we[0] = 1'b0;
	assign m_wdata[0] = 64'd0;
	assign m_be[0] = 8'hff;

	// ---------------------------------------------------------------- textures: a codebook (256 beats) as four bursts
	logic [1:0]  tx_sub;
	assign m_rd[2]    = tx_req;
	assign m_we[2]    = 1'b0;
	assign m_addr[2]  = TEXW + {5'd0, tx_addr} + {17'd0, tx_sub, 6'd0};
	assign m_burst[2] = tx_beats[8] ? 8'd64 : 8'd4;
	assign m_wdata[2] = 64'd0;
	assign m_be[2]    = 8'hff;
	assign tx_ack     = tx_req && !m_busy[2] && (!tx_beats[8] || tx_sub == 2'd3);
	assign tx_valid   = m_rvalid[2];
	always_ff @(posedge clk)
		if (hold) tx_sub <= 2'd0;
		else if (tx_req && !m_busy[2] && tx_beats[8]) tx_sub <= tx_sub + 2'd1;

	// ---------------------------------------------------------------- lists: the list builder writes, the tile core reads
	wire         lbph = (kst == K_LB || kst == K_LBW);
	assign m_rd[3]    = !lbph && lm_req;
	assign m_we[3]    = lbph && lw_valid;
	assign m_addr[3]  = LST + (lbph ? {1'b0, lw_addr} : {1'b0, lm_addr});
	assign m_burst[3] = lbph ? 8'd1 : lm_len;
	assign m_wdata[3] = lw_data;
	assign m_be[3]    = 8'hff;
	assign lw_ready   = lbph && !m_busy[3];
	assign lm_ack     = !lbph && lm_req && !m_busy[3];
	assign lm_valid   = m_rvalid[3];

	// ---------------------------------------------------------------- the image: streamed download, the player's reads
	logic [63:0] dw_data, wb_data;
	logic [7:0]  dw_be, wb_be;
	logic [23:0] dw_beat, wb_beat;
	logic        dw_pend, dl_active_d;
	logic        k_rd;
	logic [24:0] k_addr;
	logic [7:0]  k_burst;
	assign dl_wait    = dw_pend;
	assign m_we[4]    = dw_pend;
	assign m_rd[4]    = !dw_pend && k_rd;
	assign m_addr[4]  = dw_pend ? IMG + {1'b0, wb_beat} : k_addr;
	assign m_burst[4] = dw_pend ? 8'd1 : k_burst;
	assign m_wdata[4] = wb_data;
	assign m_be[4]    = wb_be;
	always_ff @(posedge clk)
	begin
		dl_active_d <= dl_active;
		if (dw_pend && !m_busy[4]) dw_pend <= 1'b0;
		if (dl_wr)
		begin
			if ((dl_addr[26:3] != dw_beat) && (dw_be != 8'd0))
			begin
				wb_data <= dw_data; wb_be <= dw_be; wb_beat <= dw_beat;
				dw_pend <= 1'b1;
				dw_data <= 64'd0;
				dw_data[8 * dl_addr[2:0] +: 8] <= dl_data;
				dw_be <= 8'd1 << dl_addr[2:0];
			end
			else
			begin
				dw_data[8 * dl_addr[2:0] +: 8] <= dl_data;
				dw_be[dl_addr[2:0]] <= 1'b1;
			end
			dw_beat <= dl_addr[26:3];
		end
		else if (!dl_active && dl_active_d && dw_be != 8'd0)
		begin
			wb_data <= dw_data; wb_be <= dw_be; wb_beat <= dw_beat;
			dw_pend <= 1'b1;
			dw_be <= 8'd0;
		end
		if (rst) begin dw_pend <= 1'b0; dw_be <= 8'd0; end
	end

	// ---------------------------------------------------------------- the player
	logic [7:0]  fields, lates;
	logic [23:0] rclk, rclk_last, lbclk;
	logic [15:0] sclate;
	logic        rendering, rdone, ddr_r_seen, ddr_w_seen;
	logic [1:0]  hdr_i;
	always_ff @(posedge clk)
	begin
		lb_start <= 1'b0;
		lb_finish <= 1'b0;
		c_start <= 1'b0;
		pal_we <= 1'b0;
		if (m_rvalid != '0) ddr_r_seen <= 1'b1;
		if (ddr_we && !ddr_busy) ddr_w_seen <= 1'b1;
		if (sc_late && sclate != 16'hffff) sclate <= sclate + 16'd1;

		case (kst)
			K_WAIT:
				if (go && !dw_pend) begin k_rd <= 1'b1; k_addr <= IMG; k_burst <= 8'd4; hdr_i <= 2'd0; kst <= K_HDR; end
			K_HDR:
				if (!m_busy[4]) begin k_rd <= 1'b0; kst <= K_HDRW; end
			K_HDRW:
				if (m_rvalid[4])
				begin
					hdr_i <= hdr_i + 2'd1;
					case (hdr_i)
						2'd0: n_words <= m_rdata[63:32];
						2'd1: begin bg_argb <= m_rdata[31:0]; bg_depth <= m_rdata[63:32]; end
						2'd2: pal_ctrl <= m_rdata[1:0];
						default: ;
					endcase
					if (hdr_i == 2'd0 && m_rdata[31:0] != 32'h3150_5741) kst <= K_BAD;
					if (hdr_i == 2'd3) begin pi <= 10'd0; kst <= K_PAL; end
				end
			// the palette: a beat (two entries) at a time
			K_PAL:
			begin
				k_rd <= 1'b1; k_addr <= PALW + {15'd0, pi}; k_burst <= 8'd1;
				if (k_rd && !m_busy[4]) begin k_rd <= 1'b0; kst <= K_PALW; end
			end
			K_PALW:
				if (m_rvalid[4])
				begin
					pbeat <= m_rdata;
					pal_we <= 1'b1; pal_waddr <= {pi[8:0], 1'b0}; pal_wdata <= m_rdata[31:0];
					kst <= K_PALH;
				end
			K_PALH:
			begin
				pal_we <= 1'b1; pal_waddr <= {pi[8:0], 1'b1}; pal_wdata <= pbeat[63:32];
				pi <= pi + 10'd1;
				kst <= (pi == 10'd511) ? K_LB : K_PAL;
			end
			// the lists, from the stream
			K_LB:
				if (!c_busy && fbw_idle)
				begin
					built_p240 <= p240;
					lb_start <= 1'b1;
					sf_wp <= 8'd0; sf_rp <= 8'd0; sf_ask <= 8'd0; s_beats <= 21'd0; s_words <= 21'd0; s_hi <= 1'b0;
					lbclk <= 24'd0;
					kst <= K_LBW;
				end
			K_LBW:
			begin
				if (lbclk != 24'hffffff) lbclk <= lbclk + 24'd1;
				// ask for the next 64 beats when they fit
				if (!k_rd && s_beats != s_total && {1'b0, sf_n} + {1'b0, sf_ask} <= 9'd64)
				begin
					k_rd <= 1'b1;
					k_addr <= STRW + {4'd0, s_beats};
					k_burst <= (s_total - s_beats >= 21'd64) ? 8'd64 : 8'(s_total - s_beats);
				end
				if (k_rd && !m_busy[4])
				begin
					k_rd <= 1'b0;
					s_beats <= s_beats + {13'd0, k_burst};
					sf_ask <= sf_ask + k_burst - 8'(m_rvalid[4]);
				end
				else if (m_rvalid[4])
					sf_ask <= sf_ask - 8'd1;
				if (m_rvalid[4]) sf_wp <= sf_wp + 8'd1;
				if (ta_valid && ta_ready)
				begin
					s_words <= s_words + 21'd1;
					s_hi <= !s_hi;
					if (s_hi) sf_rp <= sf_rp + 8'd1;
					if (s_words + 21'd1 == n_words[20:0]) lb_finish <= 1'b1;
				end
				if (n_words == 32'd0 && !lb_finish && s_words == 21'd0) begin lb_finish <= 1'b1; s_words <= 21'd1; end
				if (lb_done) begin rdone <= 1'b0; rendering <= 1'b0; kst <= K_RUN; end
			end
			// a field at every vertical blank
			K_RUN:
			begin
				if (rendering)
				begin
					rclk <= rclk + 24'd1;
					if (!c_busy && !c_start && fbw_idle)
					begin
						rendering <= 1'b0;
						rdone <= 1'b1;
						rclk_last <= rclk;
					end
				end
				if (vbl_start)
				begin
					if (rendering)
					begin
						if (lates != 8'hff) lates <= lates + 8'd1;
					end
					else if (p240 != built_p240)
						kst <= K_LB;            // the mode changed: build the lists again
					else
					begin
						if (built_p240)
						begin
							// the field drawn last is shown from the next frame; draw the next into the other parity
							if (rdone) begin dpar <= wpar; wpar <= !wpar; end
							c_field <= 1'b0;
						end
						else
							c_field <= fld ^ swap;  // the rows just shown
						c_start <= 1'b1;
						rendering <= 1'b1;
						rdone <= 1'b0;
						rclk <= 24'd0;
						fields <= fields + 8'd1;
					end
				end
			end
			K_BAD: ;
			default: kst <= K_WAIT;
		endcase

		if (hold || !go)
		begin
			kst <= K_WAIT;
			k_rd <= 1'b0;
			rendering <= 1'b0;
			rdone <= 1'b0;
			wpar <= 1'b1;
			dpar <= 1'b0;
			fields <= 8'd0;
			lates <= 8'd0;
			sclate <= 16'd0;
			built_p240 <= p240;
		end
		if (rst) begin ddr_r_seen <= 1'b0; ddr_w_seen <= 1'b0; end
	end

	// ---------------------------------------------------------------- DDR3
	assign flush = {hold, hold, hold, hold, 1'b0};
	aw2d_ddrarb #(.N(N)) u_arb (
		.clk, .rst, .wovr('0), .rdhi('0), .flush, .quiet,
		.m_rd, .m_we, .m_addr, .m_burst, .m_wdata, .m_be, .m_busy, .m_rvalid, .m_rdata,
		.ddr_busy, .ddr_burst, .ddr_addr, .ddr_dout, .ddr_dout_ready, .ddr_rd, .ddr_din, .ddr_be, .ddr_we, .w_take(), .w_own(), .dbg(arb_dbg)
	);

	// ---------------------------------------------------------------- the diagnostic overlay's rows
	//   row 0: fields drawn [7:0] | fields late [7:0] | state [3:0], lists built for 240p, image ok (not K_BAD), the list
	//          builder dropped entries, tile core busy, DDR3 read data seen, DDR3 write taken, image there (go), drawing,
	//          the scan-out's flicker filter on (this field), 000
	//   row 1: clocks the last field took to draw [23:0] (a field lasts 1,350,000 at 81 MHz) | 0
	//   row 2: clocks the list builder took [23:0] | 0
	//   row 3: the arbiter [15:0] | lines shown before they were fetched [15:0]
	//   row 4: stream words [23:0] | palette format [1:0], 0
	assign dbg = {
		fields, lates, kst, built_p240, kst != K_BAD, lb_dropped != 16'd0, c_busy, ddr_r_seen, ddr_w_seen, go, rendering,
		sc_flt, 3'd0,
		rclk_last, 8'd0,
		lbclk, 8'd0,
		arb_dbg, sclate,
		n_words[23:0], pal_ctrl, 6'd0};
endmodule
`default_nettype wire
