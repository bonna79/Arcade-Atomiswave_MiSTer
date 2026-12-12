// Scan-out for the 2D renderer: 640 pixels a line at 13.5 MHz (81 MHz / 6), NTSC line timing (858 samples, 15.73 kHz),
// from a frame buffer in DDR3: 480 rows of 640 pixels, xRGB8888, two pixels a 64-bit beat, a row every 512 beats.
//   480i  (p240 = 0): 525 lines a frame in two fields, 263 and 262 lines; field 1's vertical sync starts half a line
//         late. Field f shows rows 2 * n + (f ^ swap). VGA_F1 (field) tells the scaler which field it gets.
//   240p  (p240 = 1): 262 lines a frame, progressive; it shows rows 2 * n + dpar, dpar taken at the frame's start (the
//         renderer draws into the other parity meanwhile).
//   480i with the flicker filter (filt = 1): each line shown is a quarter of the row above, half its own row and a
//         quarter of the row below (Holly's vertical filter with the games' Y_COEFF 0x8040; the top and bottom rows
//         stand in for the missing ones), so a one-row detail shows in both fields and does not flicker at 30 Hz.
// Active: 240 lines from the field's first line, 640 samples from the line's first. Lines are fetched (five bursts of 64
// beats; with the filter the rows below and above too, fifteen) up to three ahead of the one shown, into a four-line
// buffer, as in gaelco3d-mister's g3d_scanout.sv (the same owner): a stall of the DDR3 port (shared with the ARM and
// MiSTer's scaler) up to about three lines long is absorbed. `late` pulses when a line starts to be shown before its
// fetch is complete. The filter reads the line buffer three times a pixel, so CDIV must be at least 6.
//   480p  (p480 = 1 with p240 = 1): the 240p picture for an HDMI monitor or a 31 kHz VGA display: CEA-861's
//         720 x 480p at 59.94 Hz (858 x 525, 31.47 kHz), a pixel every CDIV / 2 clocks (27 MHz from 81), each 240p
//         line shown twice. The 640 pixels sit in the middle of the 720 (40 black ones either side); hblank and
//         vblank mark the whole 720 x 480, so the HDMI DE is the standard one. The fetches and the line buffer
//         work on the 240 lines as in 240p (a line every two shown), at the same rate; ce_spg keeps the 13.5 MHz
//         ticks of the 15 kHz modes for Holly's sync generator.
`default_nettype none
module aw2d_scanout #(
	parameter int CDIV = 6              // clocks a pixel
) (
	input  logic        clk,
	input  logic        rst,
	input  logic [24:0] fb_base,        // the frame buffer (DDR3 word address)
	input  logic        p240,           // taken at a frame's start
	input  logic        p480,           // with p240: 480p (31 kHz, each line twice); taken at a frame's start
	input  logic        swap,           // 480i: show the fields' rows the other way round
	input  logic        filt,           // 480i: the flicker filter; taken at a frame's start
	input  logic        dpar,           // 240p: the row parity to show; taken at a frame's start
	output logic        vbl_start,      // one clock, at a field's first vblank line
	output logic        fld,            // the field shown now (480i), 0 in 240p
	output logic        flt,            // the field shown now is filtered
	output logic        late,

	output logic        ce_pix,
	output logic        ce_spg,         // 13.5 MHz in every mode (480p: every other pixel), for the sync generator
	output logic        hblank,
	output logic        vblank,
	output logic        hsync,
	output logic        vsync,
	output logic        field,          // VGA_F1
	output logic [23:0] rgb,

	output logic        mem_rd,
	output logic [24:0] mem_addr,
	output logic [7:0]  mem_burst,
	input  logic        mem_busy,
	input  logic        mem_rvalid,
	input  logic [63:0] mem_rdata
);
	localparam int HTOT = 858, HACT = 640, HS0 = 696, HS1 = 760, HHALF = 429;
	localparam int VACT = 240, VS0 = 244, VS1 = 247;
	// 480p (CEA-861 720 x 480p): the 720 active from hc 0, the picture's 640 from hc 40; sync after a 16 / 9 porch
	localparam int DACT = 720, DOFF = 40, DHS0 = 736, DHS1 = 798, DVTOT = 525, DVS0 = 489, DVS1 = 495;

	logic [2:0]  cdiv;
	logic [9:0]  hc, vc;
	logic        tick;
	logic        il;                    // this frame is interlaced
	logic        dbl, n_dbl;            // this frame is 480p (each line twice); the next one's
	logic        par;                   // 240p: the parity shown this frame
	logic        n_il, n_fld, n_par;    // the next field's, settled on the last but one line (its first lines are
	logic        n_flt;
	logic        rpar, rflt;            // fetched on the last one); the row parity of the lines being fetched, and
	                                    // whether their rows below and above are fetched too
	logic [24:0] base;
	assign tick = (cdiv == (dbl ? 3'(CDIV / 2 - 1) : 3'(CDIV - 1)));
	wire  [9:0]  vtot = dbl ? 10'(DVTOT) : !il ? 10'd262 : fld ? 10'd262 : 10'd263;
	// the 240-line count the fetches and the line buffer work on: in 480p a line every two shown
	wire  [9:0]  lv = dbl ? {1'b0, vc[9:1]} : vc;
	// 480p: the next frame is settled a line earlier, so its first lines are fetched during the last two (each half
	// as long as a 15 kHz line)
	wire  [9:0]  vset = dbl ? vtot - 10'd3 : vtot - 10'd2;
	// the line shown next (at the end of this one), in the 240-line count
	wire  [9:0]  nvc = (vc == vtot - 10'd1) ? 10'd0 : vc + 10'd1;
	wire  [9:0]  nlv = dbl ? {1'b0, nvc[9:1]} : nvc;
	// the picture's pixel: in 480p 40 to the right (below hc 40 it wraps past 640 and is black)
	wire  [9:0]  hp = dbl ? hc - 10'(DOFF) : hc;

	// line buffer: line n at (n & 3) * 1024: its row at +0, the row below at +320, the row above at +640 (320 beats each)
	logic        lb_we_q;
	logic [11:0] lb_wa_q;
	logic [63:0] lb_wd_q, rq;
	logic [11:0] raddr;
	(* ramstyle = "M10K" *) logic [63:0] lbuf [0:4095];
	always_ff @(posedge clk) begin
		if (lb_we_q) lbuf[lb_wa_q] <= lb_wd_q;
		rq <= lbuf[raddr];
	end
	logic [8:0]  widx;                  // beat of the row
	logic [1:0]  fpart;                 // the row being fetched: 0 the line's, 1 below, 2 above
	logic [9:0]  fetch_line, nf, ndone;
	typedef enum logic [1:0] { F_IDLE, F_REQ, F_DATA } fst_t;
	fst_t fst;
	wire  [9:0]  rcur = {fetch_line[8:0], rpar};
	wire  [9:0]  row = (fpart == 2'd1) ? ((rcur == 10'd479) ? rcur : rcur + 10'd1) :
	                   (fpart == 2'd2) ? ((rcur == 10'd0) ? rcur : rcur - 10'd1) : rcur;
	wire  [9:0]  poff = (fpart == 2'd1) ? 10'd320 : (fpart == 2'd2) ? 10'd640 : 10'd0;

	always_ff @(posedge clk)
	begin
		vbl_start <= 1'b0;
		late <= 1'b0;
		lb_we_q <= (fst == F_DATA) && mem_rvalid;
		lb_wa_q <= {fetch_line[1:0], poff + {1'b0, widx}};
		lb_wd_q <= mem_rdata;
		cdiv <= tick ? 3'd0 : cdiv + 3'd1;
		if (tick)
		begin
			if (hc == 10'(HTOT - 1))
			begin
				hc <= 10'd0;
				if (vc == vtot - 10'd1)
				begin
					vc <= 10'd0;
					il <= n_il;
					dbl <= n_dbl;
					fld <= n_fld;
					par <= n_par;
					flt <= n_flt;
				end
				else
					vc <= vc + 10'd1;
				if (vc == (dbl ? 10'(2 * VACT - 1) : 10'(VACT - 1)))
					vbl_start <= 1'b1;
				// the buffer is taken on the last vblank line (480p: the last but one), before line 0 is fetched; the
				// fetches start over
				if (vc == vset)
				begin
					base <= fb_base;
					nf <= 10'd0;
					ndone <= 10'd0;
					// the next field: 480i alternates; the mode and the 240p parity are taken for a new frame
					if (!il || fld)
					begin
						n_il <= !p240; n_fld <= 1'b0; n_par <= dpar; n_dbl <= p240 && p480;
						rpar <= p240 ? dpar : swap;
						n_flt <= !p240 && filt; rflt <= !p240 && filt;
					end
					else
					begin
						n_il <= il; n_fld <= 1'b1; n_par <= par; n_dbl <= 1'b0;
						rpar <= !swap;
						n_flt <= flt; rflt <= flt;
					end
				end
				// the line about to be shown: all there?
				if (nlv < 10'(VACT) && ndone <= nlv)
					late <= 1'b1;
			end
			else
				hc <= hc + 10'd1;
		end

		case (fst)
			F_IDLE:
				if (nf < 10'(VACT) && ((lv >= 10'(VACT)) ? (vc > vset && nf < 10'd3) : (nf <= lv + 10'd3)))
				begin
					fetch_line <= nf;
					nf <= nf + 10'd1;
					widx <= 9'd0;
					fpart <= 2'd0;
					fst <= F_REQ;
				end
			F_REQ:
				if (!mem_busy)
					fst <= F_DATA;
			F_DATA:
				if (mem_rvalid)
				begin
					widx <= widx + 9'd1;
					if (widx == 9'd319)
					begin
						if (rflt && fpart != 2'd2)
						begin
							fpart <= fpart + 2'd1;  // the filter's next row
							widx <= 9'd0;
							fst <= F_REQ;
						end
						else
						begin
							ndone <= ndone + 10'd1;
							fst <= F_IDLE;
						end
					end
					else if (widx[5:0] == 6'd63)
						fst <= F_REQ;           // the row's next burst
				end
			default: fst <= F_IDLE;
		endcase

		if (rst)
		begin
			hc <= 10'd0;
			vc <= 10'd0;
			fld <= 1'b0;
			il <= 1'b1;
			dbl <= 1'b0; n_dbl <= 1'b0;
			par <= 1'b0;
			n_il <= 1'b1; n_fld <= 1'b0; n_par <= 1'b0; rpar <= 1'b0;
			flt <= 1'b0; n_flt <= 1'b0; rflt <= 1'b0;
			fst <= F_IDLE;
			nf <= 10'(VACT);
			ndone <= 10'(VACT);
		end
	end

	always_comb
	begin
		mem_rd = (fst == F_REQ);
		mem_addr = base + {6'd0, row, 9'd0} + {16'd0, widx};
		mem_burst = 8'd64;
	end

	// a quarter, a half and a quarter, channel by channel
	function automatic logic [23:0] blend(input logic [23:0] a, input logic [23:0] c, input logic [23:0] b);
		for (int k = 0; k < 3; k++)
		begin
			logic [9:0] s;
			s = {2'd0, a[8 * k +: 8]} + {1'b0, c[8 * k +: 8], 1'b0} + {2'd0, b[8 * k +: 8]};
			blend[8 * k +: 8] = s[9:2];
		end
	endfunction

	// pixel out, registered on the same edge that advances the counters (the outputs describe the pixel just counted).
	// The line buffer is read every clock: the pixel's own row (the read the unfiltered output uses, two clocks before
	// the tick) and, in the first three clocks after a tick, its row, the row below and the row above for the filter.
	logic [63:0] cur_q, bel_q, abv_q;
	always_ff @(posedge clk)
	begin
		// (480p: a pixel every 3 clocks, no filter: the pixel's own row, read in the clock after the tick)
		case (dbl ? 3'd0 : cdiv)
			3'd1:    raddr <= {lv[1:0], 10'd320 + {1'b0, hp[9:1]}};
			3'd2:    raddr <= {lv[1:0], 10'd640 + {1'b0, hp[9:1]}};
			default: raddr <= {lv[1:0], 1'b0, hp[9:1]};
		endcase
		if (cdiv == 3'd2) cur_q <= rq;
		if (cdiv == 3'd3) bel_q <= rq;
		if (cdiv == 3'd4) abv_q <= rq;
		ce_pix <= tick;
		ce_spg <= tick && (!dbl || hc[0]);
		if (tick)
		begin
			logic [31:0] p;
			logic        vs;
			p = hp[0] ? rq[63:32] : rq[31:0];
			if (flt)
				p[23:0] = blend(hc[0] ? abv_q[55:32] : abv_q[23:0], hc[0] ? cur_q[55:32] : cur_q[23:0],
				                hc[0] ? bel_q[55:32] : bel_q[23:0]);
			hblank <= dbl ? hc >= 10'(DACT) : hc >= 10'(HACT);
			vblank <= lv >= 10'(VACT);
			hsync <= dbl ? (hc >= 10'(DHS0)) && (hc < 10'(DHS1)) : (hc >= 10'(HS0)) && (hc < 10'(HS1));
			// field 1 of an interlaced frame: the vertical sync half a line early (spacing 262.5 lines both ways)
			if (dbl)
				vs = (vc >= 10'(DVS0)) && (vc < 10'(DVS1));
			else if (il && fld)
				vs = (vc > 10'(VS0 - 1) || (vc == 10'(VS0 - 1) && hc >= 10'(HHALF))) &&
				     (vc < 10'(VS1 - 1) || (vc == 10'(VS1 - 1) && hc < 10'(HHALF)));
			else
				vs = (vc >= 10'(VS0)) && (vc < 10'(VS1));
			vsync <= vs;
			field <= il && fld;
			if (hp < 10'(HACT) && lv < 10'(VACT))
				rgb <= p[23:0];
			else
				rgb <= 24'd0;
		end
	end
endmodule
`default_nettype wire
