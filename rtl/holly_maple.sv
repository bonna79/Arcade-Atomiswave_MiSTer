// holly_maple.sv: Holly's Maple DMA with the Atomiswave's controllers behind it, as Flycast's maple_DoDma (maple_if.cpp)
// and maple_atomiswave_controller (maple_devs.cpp) do it. Started by SB_MDST: from SB_MDSTAR it reads the command list
// in main RAM, a transfer at a time:
//   word 0  bit 31 the last transfer, bits 17:16 the bus (0-3), bits 10:8 the pattern, bits 7:0 the frame's words - 1
//   word 1  where the answer goes (pattern 0 only)
//   then the frame: command (7:0), recipient (15:8), sender (23:16), words (31:24), and its data
// Pattern 0 (start) sends the frame and writes the answer; patterns 2, 3, 4, 7 (light-gun occupy, reset, cancel, NOP) are
// one word and do nothing here. With SB_MMSEL 0 every frame word is byte-swapped both ways.
// A controller on bus b (present[b]) answers a frame for its main unit (recipient bits 4:0 clear; nothing is plugged into
// its expansion slots): device request (1) and all-status (2) with its fixed status, get condition (9) with its buttons
// (pad[b], the AW key bits, 1 = pressed; opposite directions both held read as neither), two axes at 0x80 and the
// bus's four analogue axes (axis[b], axis 2 in bits 7:0 to axis 5 in 31:24; 0x80 each when it has none), reset (3)
// and kill (4) with a bare reply, anything else "unknown command". Elsewhere the answer is 0xFFFFFFFF (no device).
// The answer's header: reply code, the frame's sender and recipient swapped, its words.
// A light gun on bus b (gun[b]; the gun games have theirs on buses 2 and 3, their buttons' controllers on 0 and 1) is
// Flycast's atomiswave_lightgun: its own status (function 0x81000000, "Dreamcast Gun"; all-status gives the same 28
// words), get condition with only BTN0, the trigger (gun_trig), and no axes. Pattern 2 on its bus aims it: occ_set
// with the bus (holly_pvr.sv then latches SPG_TRIGGER_POS at the aimed line), and the list's end is not signalled
// until the next vblank-out (occ_end) or a pattern 4: SB_MDST stays set meanwhile (holly_pvr.sv clears it at the aimed
// line or at vblank-in, without the interrupt), as Flycast's SDCKBOccupied.
// A mouse on bus b (mouse[b]; Sega Bass Fishing Challenge's two trackballs, on buses 2 and 3) is Flycast's maple_mouse:
// its own status (function 0x00020000, "Emulated Dreamcast Mouse"; all-status the same 28 words), get condition with no
// buttons and eight 0x200-centred axes: X and Y of the motion since the last read (axis[b], {Y, X}; aw_track.sv), the
// rest 0x200. mou_take[b] while that word is taken (aw_track.sv empties the motion it holds).
// SB_MDST's done (holly_sb md_done, ISTNRM bit 12) when the last transfer is answered. One word at a time over DDR3.
`default_nettype none
module holly_maple
	import aw_pkg::*;
(
	input  logic        clk,
	input  logic        rst,
	input  logic        start,          // holly_sb md_start
	input  logic [31:0] mdstar,
	input  logic        mmsel,
	input  logic [3:0]  present,        // a controller on each bus
	input  logic [15:0] pad [0:3],      // AW key bits, 1 = pressed: 0 BTN2, 1 BTN1, 2 BTN0, 3 START, 4 UP, 5 DOWN,
	                                    // 6 LEFT, 7 RIGHT, 9 BTN4, 10 BTN3, 13 SERVICE, 14 TEST
	input  logic [31:0] axis [0:3],     // the controller's analogue axes 2 to 5; a mouse's {Y, X}
	input  logic [3:0]  gun,            // the bus's device is a light gun
	input  logic [3:0]  gun_trig,       // its trigger
	input  logic [3:0]  mouse,          // the bus's device is a mouse
	output logic [3:0]  mou_take,       // its motion is read
	output logic        occ_set,        // a gun is aimed (pattern 2 on its bus)
	output logic [1:0]  occ_bus,
	input  logic        occ_end,        // vblank-out
	output logic        done,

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
	// the controller's device status (28 words) and the all-status extra (20 words), as Flycast's
	// maple_sega_controller writes them (AW caps 0xFF663F00); generated
	function automatic logic [31:0] status_word(input logic [5:0] i);
		case (i)
			6'd0: return 32'h01000000;
			6'd1: return 32'hFF663F00;
			6'd2: return 32'h00000000;
			6'd3: return 32'h00000000;
			6'd4: return 32'h724400FF;
			6'd5: return 32'h636D6165;
			6'd6: return 32'h20747361;
			6'd7: return 32'h746E6F43;
			6'd8: return 32'h6C6C6F72;
			6'd9: return 32'h20207265;
			6'd10: return 32'h20202020;
			6'd11: return 32'h20202020;
			6'd12: return 32'h646F7250;
			6'd13: return 32'h64656375;
			6'd14: return 32'h20794220;
			6'd15: return 32'h5520726F;
			6'd16: return 32'h7265646E;
			6'd17: return 32'h63694C20;
			6'd18: return 32'h65736E65;
			6'd19: return 32'h6F724620;
			6'd20: return 32'h4553206D;
			6'd21: return 32'h45204147;
			6'd22: return 32'h5245544E;
			6'd23: return 32'h53495250;
			6'd24: return 32'h4C2C5345;
			6'd25: return 32'h202E4454;
			6'd26: return 32'h20202020;
			6'd27: return 32'h01F401AE;
			6'd28: return 32'h73726556;
			6'd29: return 32'h206E6F69;
			6'd30: return 32'h31302E31;
			6'd31: return 32'h39312C30;
			6'd32: return 32'h302F3839;
			6'd33: return 32'h38322F39;
			6'd34: return 32'h3531332C;
			6'd35: return 32'h3132362D;
			6'd36: return 32'h42412D31;
			6'd37: return 32'h2C202020;
			6'd38: return 32'h6C616E41;
			6'd39: return 32'h4D20676F;
			6'd40: return 32'h6C75646F;
			6'd41: return 32'h203A2065;
			6'd42: return 32'h20656854;
			6'd43: return 32'h20687434;
			6'd44: return 32'h74696445;
			6'd45: return 32'h2E6E6F69;
			6'd46: return 32'h20382F35;
			6'd47: return 32'h46442B20;
			default: return 32'h0;
		endcase
	endfunction

	function automatic logic [31:0] swap32(input logic [31:0] w);
		return {w[7:0], w[15:8], w[23:16], w[31:24]};
	endfunction

	typedef enum logic [3:0] { S_IDLE, S_H1, S_H1W, S_H2, S_H2W, S_FH, S_FHW, S_ANS, S_WR, S_NEXT, S_DONE } st_t;
	st_t st;
	logic [28:0] addr, ra;              // the list; the word being read
	logic [31:0] h1, h2, fh;
	logic [5:0]  n, i;                  // the answer's words after its header; the word being written
	logic [7:0]  resp;
	logic        nodev;
	logic        isgun;                 // the frame's device is a gun
	logic        ismou;                 // a mouse
	logic        occ;                   // a gun holds the bus: the list's end waits for vblank-out
	// a gun's status where it differs from the controller's
	function automatic logic [31:0] gun_word(input logic [5:0] i);
		case (i)
			6'd0: return 32'h81000000;
			6'd1: return 32'h00000000;
			6'd2: return 32'hFE000000;
			6'd4: return 32'h72440001;
			6'd7: return 32'h206E7547;
			6'd8, 6'd9: return 32'h20202020;
			6'd27: return 32'h01200069;
			default: return status_word(i);
		endcase
	endfunction
	// a mouse's (Flycast's maple_mouse: 3 buttons, 3 axes, its own name and currents)
	function automatic logic [31:0] mou_word(input logic [5:0] i);
		case (i)
			6'd0: return 32'h00020000;
			6'd1: return 32'h00070E00;
			6'd4: return 32'h6D4500FF;
			6'd5: return 32'h74616C75;
			6'd6: return 32'h44206465;
			6'd7: return 32'h6D616572;
			6'd8: return 32'h74736163;
			6'd9: return 32'h756F4D20;
			6'd10: return 32'h20206573;
			6'd27: return 32'h01F40190;
			default: return status_word(i);
		endcase
	endfunction
	logic [31:0] w;                     // the word being written
	logic [28:0] wa;

	wire rd_take = m_rd && !m_busy;
	// the word to read in S_H1 / S_H2 / S_FH (kept in ra when the read is taken)
	wire [28:0] raddr = addr + ((st == S_H2) ? 29'd4 : (st == S_FH) ? 29'd8 : 29'd0);
	wire wr_take = m_we && !m_busy;

	always_comb
	begin
		m_rd = (st == S_H1 || st == S_H2 || st == S_FH);
		m_we = (st == S_WR);
		m_addr = MAIN_BASE + {5'd0, (st == S_WR ? wa[23:3] : raddr[23:3])};
		m_burst = 8'd1;
		m_wdata = {w, w};
		m_be = wa[2] ? 8'hF0 : 8'h0F;
	end
	wire [31:0] rword = ra[2] ? m_rdata[63:32] : m_rdata[31:0];

	// the controller's buttons on bus b, as maple_atomiswave_controller::getButtonState (active low, 16 bits)
	function automatic logic [15:0] buttons(input logic [15:0] p);
		logic [15:0] k;
		k = ~p;
		if (k[4] == 1'b0 && k[5] == 1'b0) begin k[4] = 1'b1; k[5] = 1'b1; end
		if (k[6] == 1'b0 && k[7] == 1'b0) begin k[6] = 1'b1; k[7] = 1'b1; end
		return k;
	endfunction

	// word i of the answer (0: the header)
	logic [31:0] ans;
	always_comb
	begin
		logic [1:0] bus;
		bus = h1[17:16];
		if (nodev) ans = 32'hFFFF_FFFF;
		else if (i == 6'd0) ans = {2'd0, n, fh[15:8], fh[23:16], resp};
		else if (resp == 8'd8)
			case (i)
				6'd1: ans = ismou ? 32'h0002_0000 : 32'h0100_0000;
				6'd2: ans = ismou ? 32'h0000_00FF : isgun ? {16'h0000, 13'h1FFF, !gun_trig[bus], 2'b11} : {16'h8080, buttons(pad[bus])};
				6'd3: ans = isgun ? 32'h8080_8080 : axis[bus];
				default: ans = isgun ? 32'h8080_8080 : ismou ? 32'h0200_0200 : axis[bus];
			endcase
		else ans = isgun ? gun_word(i - 6'd1) : ismou ? mou_word(i - 6'd1) : status_word(i - 6'd1);
		if (!mmsel) ans = swap32(ans);
	end

	always_comb
	begin
		mou_take = 4'd0;
		mou_take[h1[17:16]] = st == S_ANS && resp == 8'd8 && ismou && !nodev && i == 6'd3;
	end

	always_ff @(posedge clk)
	begin
		done <= 1'b0;
		occ_set <= 1'b0;
		if (occ_end && occ) begin done <= 1'b1; occ <= 1'b0; end
		case (st)
			S_IDLE:
				if (start) begin addr <= {mdstar[28:5], 5'd0}; st <= S_H1; end
			S_H1: if (rd_take) begin ra <= raddr; st <= S_H1W; end
			S_H1W:
				if (m_rvalid)
				begin
					h1 <= rword;
					st <= (rword[10:8] == 3'd0) ? S_H2 : S_NEXT;
					if (rword[10:8] == 3'd2 && gun[rword[17:16]])
					begin
						occ <= 1'b1; occ_set <= 1'b1; occ_bus <= rword[17:16];
					end
					if (rword[10:8] == 3'd4) occ <= 1'b0;
				end
			S_H2: if (rd_take) begin ra <= raddr; st <= S_H2W; end
			S_H2W:
				if (m_rvalid) begin h2 <= {3'd0, rword[28:5], 5'd0}; st <= S_FH; end
			S_FH: if (rd_take) begin ra <= raddr; st <= S_FHW; end
			S_FHW:
				if (m_rvalid)
				begin
					logic [31:0] f;
					logic dev;
					f = mmsel ? rword : swap32(rword);
					fh <= f;
					dev = present[h1[17:16]] && (f[12:8] == 5'd0);
					nodev <= !dev;
					isgun <= gun[h1[17:16]];
					ismou <= mouse[h1[17:16]];
					case (f[7:0])
						8'd1: begin resp <= 8'd5; n <= 6'd28; end
						8'd2: begin resp <= 8'd6; n <= (gun[h1[17:16]] || mouse[h1[17:16]]) ? 6'd28 : 6'd48; end
						8'd9: begin resp <= 8'd8; n <= mouse[h1[17:16]] ? 6'd6 : 6'd3; end
						8'd3, 8'd4: begin resp <= 8'd7; n <= 6'd0; end
						default: begin resp <= 8'hFD; n <= 6'd0; end
					endcase
					if (!dev) n <= 6'd0;
					i <= 6'd0;
					st <= S_ANS;
				end
			S_ANS:
			begin
				w <= ans;
				wa <= h2[28:0] + {21'd0, i, 2'd0};
				st <= S_WR;
			end
			S_WR:
				if (wr_take)
				begin
					i <= i + 6'd1;
					st <= (i == n) ? S_NEXT : S_ANS;
				end
			S_NEXT:
			begin
				addr <= addr + ((h1[10:8] == 3'd0) ? {17'd0, {2'd0, h1[7:0]} + 10'd3, 2'd0} : 29'd4);
				st <= h1[31] ? S_DONE : S_H1;
			end
			S_DONE:
			begin
				if (!occ) done <= 1'b1;
				st <= S_IDLE;
			end
			default: st <= S_IDLE;
		endcase
		if (rst) begin st <= S_IDLE; occ <= 1'b0; end
	end
endmodule
`default_nettype wire
