// holly_sb.sv: Holly's system block (SB, 0x005F6800-0x005F7CFF) for the 2D core: the registers as Flycast keeps them
// (hw/holly/sb.cpp, holly_intc.cpp: the same write masks, reset values and read-only values), Holly's interrupt
// controller, and the start and status lines of the DMA engines, which live outside (the CH2 engine into the tile
// accelerator, Maple, G1 from the cartridge, G2 into sound RAM).
//
// The CPU's access: 32-bit only (Flycast: "All Holly accesses are 32-bit"), word index widx = (addr - 0x005F6800) / 4;
// answered the clock after req (ack, rdata). 0x005F7000-0x005F70FF is the cartridge board's (the Atomiswave's EPR/MPR
// offsets and PIO), decoded outside.
//
// Interrupts (holly_intc.cpp): ISTNRM bits are set by nrm_ev pulses and cleared by writing 1s; ISTEXT follows its
// sources' levels (ext_lvl; writes do nothing); ISTERR bits are set by err_ev pulses and cleared by writing 1s. ISTNRM
// reads bit 31 as any ISTERR bit and bit 30 as any ISTEXT bit. Three levels, each the OR of (status & its mask) over
// the three: level 6 is the SH-4's IRL 9 (INTEVT 0x320), 4 is IRL 11 (0x360), 2 is IRL 13; irl is the highest pending,
// 15 for none. The ten 2D games take level 6 and 4 only (system.md).
//
// The registers the logic or an engine needs are flip-flops; the rest of the written values live in a block RAM
// (storage that reads back what was written, masked as Flycast masks it). Read-only registers read their fixed
// values (SB_SBREV 0x0B, SB_G2ID 0x12, SB_TFREM 8, SB_FFST 0: Holly's write buffers are never busy here).
//
// DMA starts: writing 1 to SB_C2DST, SB_MDST, SB_GDST, SB_ADST/E1ST/E2ST/DDST, SB_PDST or SB_SDST (with the channel's
// enable set where it has one) raises its st bit and pulses its start; the engine's done pulse clears it, and raises
// the channel's ISTNRM bit. What each engine does is its own; this block only holds their registers.
`default_nettype none
module holly_sb (
	input  logic        clk,
	input  logic        rst,

	input  logic        req,
	input  logic        we,
	input  logic [10:0] widx,
	input  logic [31:0] wdata,
	output logic        ack,
	output logic [31:0] rdata,

	input  logic [21:0] nrm_ev,         // ISTNRM sources: a pulse sets the bit (holly_intc.h's numbering)
	input  logic [3:0]  ext_lvl,        // ISTEXT sources, as levels: 0 GD-ROM, 1 AICA, 2 modem, 3 expansion
	input  logic [27:0] err_ev,         // ISTERR sources: a pulse sets the bit
	output logic [3:0]  irl,            // to the SH-4 (sh4_periph i_IRL): 9, 11, 13, or 15 for none

	// CH2 DMA (into the tile accelerator or texture memory)
	output logic [31:0] c2dstat,        // destination
	output logic [31:0] c2dlen,         // bytes
	output logic        c2d_start,
	input  logic        c2d_done,       // the engine finished: SB_C2DST 0, SB_C2DLEN 0, ISTNRM bit 19
	input  logic [31:0] c2dstat_end,    //   and the destination it reached (kept by the TA FIFO, advanced elsewhere)
	// Maple DMA (the controllers)
	output logic [31:0] mdstar,
	output logic        md_start,
	input  logic        md_done,        // SB_MDST 0, ISTNRM bit 12
	input  logic        md_clr,         // SB_MDST 0 alone (a light gun's line, holly_maple.sv)
	// G1 DMA (the cartridge into RAM)
	output logic [31:0] gdstar, gdlen,
	output logic        gddir,
	output logic        gd_start,
	input  logic        gd_done,        // SB_GDST 0, ISTNRM bit 14
	// G2 DMA, channel 0 (the AICA); channels 1-3 are started by no game and only hold their registers
	output logic [31:0] adstag, adstar, adlen,
	output logic        addir,
	output logic        ad_start,
	input  logic        ad_done,        // SB_ADST 0, ISTNRM bit 15
	output logic        lmmode0, lmmode1,
	output logic        mmsel,          // SB_MMSEL: 0 = Maple words byte-swapped (Flycast swap_msb)
	output logic        sfres,          // SB_SFRES written 0x7611: the game asks for a system reset
	output logic [159:0] dbg            // the diagnostic overlay: what is pending, the three levels' masks, the DMAs
);
	localparam logic [10:0]
		W_C2DSTAT = 11'h000, W_C2DLEN = 11'h001, W_C2DST = 11'h002, W_SDST = 11'h008, W_LMMODE0 = 11'h021,
		W_LMMODE1 = 11'h022, W_FFST = 11'h023, W_SFRES = 11'h024, W_SBREV = 11'h027, W_TFREM = 11'h020,
		W_ISTNRM = 11'h040, W_ISTEXT = 11'h041, W_ISTERR = 11'h042,
		W_IML2NRM = 11'h044, W_IML2EXT = 11'h045, W_IML2ERR = 11'h046,
		W_IML4NRM = 11'h048, W_IML4EXT = 11'h049, W_IML4ERR = 11'h04A,
		W_IML6NRM = 11'h04C, W_IML6EXT = 11'h04D, W_IML6ERR = 11'h04E,
		W_MDSTAR = 11'h101, W_MDEN = 11'h105, W_MDST = 11'h106,
		W_GDSTAR = 11'h301, W_GDLEN = 11'h302, W_GDDIR = 11'h303, W_GDEN = 11'h305, W_GDST = 11'h306,
		W_ADSTAG = 11'h400, W_ADSTAR = 11'h401, W_ADLEN = 11'h402, W_ADDIR = 11'h403, W_ADEN = 11'h405,
		W_ADST = 11'h406, W_E1ST = 11'h40E, W_E2ST = 11'h416, W_DDST = 11'h41E, W_G2ID = 11'h420,
		W_PDST = 11'h506, W_MMSEL = 11'h13A;

	// ---------------------------------------------------------------- Flycast's write masks (sb.cpp setRW): what a
	// register keeps of a write, and bits always set; known = 0: not a stored register (read 0, writes ignored)
	function automatic logic [64:0] wmask(input logic [10:0] w);    // {known, mask, or}
		case (w)
			11'h000: wmask = {1'b1, 32'h03ffffe0, 32'h10000000};   // C2DSTAT
			11'h001: wmask = {1'b1, 32'h00ffffe0, 32'h0};          // C2DLEN
			11'h004: wmask = {1'b1, 32'h07ffffe0, 32'h08000000};   // SDSTAW
			11'h005: wmask = {1'b1, 32'h07ffffe0, 32'h08000000};   // SDBAAW
			11'h006, 11'h007, 11'h010: wmask = {1'b1, 32'h1, 32'h0};   // SDWLT, SDLAS, DBREQM
			11'h011: wmask = {1'b1, 32'h1f, 32'h0};                // BAVLWC
			11'h012: wmask = {1'b1, 32'hf, 32'h0};                 // C2DPRYC
			11'h013: wmask = {1'b1, 32'h3, 32'h0};                 // C2DMAXL
			11'h021, 11'h022: wmask = {1'b1, 32'h1, 32'h0};        // LMMODE0/1
			11'h028: wmask = {1'b1, 32'h80000000, 32'h0};          // RBSPLT
			11'h044, 11'h045, 11'h046, 11'h048, 11'h049, 11'h04A,
			11'h04C, 11'h04D, 11'h04E: wmask = {1'b1, 32'hffffffff, 32'h0};   // IML2/4/6 NRM/EXT/ERR (stored whole)
			11'h050, 11'h054: wmask = {1'b1, 32'h003fffff, 32'h0}; // PDTNRM, G2DTNRM
			11'h051, 11'h055: wmask = {1'b1, 32'hf, 32'h0};        // PDTEXT, G2DTEXT
			11'h101: wmask = {1'b1, 32'h1fffffe0, 32'h0};          // MDSTAR
			11'h104, 11'h105, 11'h13A: wmask = {1'b1, 32'h1, 32'h0};   // MDTSEL, MDEN, MMSEL
			11'h120: wmask = {1'b1, 32'hffff130f, 32'h0};          // MSYS
			11'h122: wmask = {1'b1, 32'hffffffff, 32'h0};          // MSHTCL
			11'h301: wmask = {1'b1, 32'h1fffffe0, 32'h0};          // GDSTAR
			11'h302: wmask = {1'b1, 32'h01ffffff, 32'h0};          // GDLEN
			11'h303, 11'h305: wmask = {1'b1, 32'h1, 32'h0};        // GDDIR, GDEN
			11'h32C: wmask = {1'b1, 32'hffffffff, 32'h0};          // G1SYSM
			11'h400, 11'h401, 11'h408, 11'h409, 11'h410, 11'h411, 11'h418, 11'h419:
			         wmask = {1'b1, 32'h1fffffe0, 32'h0};          // ADSTAG/ADSTAR and E1, E2, DD's
			11'h402, 11'h40A, 11'h412, 11'h41A: wmask = {1'b1, 32'h81ffffe0, 32'h0};   // ADLEN, E1/E2/DDLEN
			11'h403, 11'h405, 11'h40B, 11'h40D, 11'h413, 11'h415, 11'h41B, 11'h41D:
			         wmask = {1'b1, 32'h1, 32'h0};                 // DIR, EN of the four G2 channels
			11'h404, 11'h40C, 11'h414, 11'h41C: wmask = {1'b1, 32'h7, 32'h0};   // TSEL of the four
			11'h407, 11'h40F, 11'h417, 11'h41F: wmask = {1'b1, 32'h1, 32'h0};   // SUSP of the four (bit 0)
			11'h424, 11'h425: wmask = {1'b1, 32'hffffffff, 32'h0}; // G2DSTO, G2TRTO
			11'h426, 11'h427: wmask = {1'b1, 32'h8, 32'h0};        // G2MDMTO, G2MDMW (as Flycast masks them)
			11'h500, 11'h501: wmask = {1'b1, 32'h1fffffe0, 32'h0}; // PDSTAP, PDSTAR
			11'h502: wmask = {1'b1, 32'h00ffffe0, 32'h0};          // PDLEN
			11'h503, 11'h504, 11'h505: wmask = {1'b1, 32'h1, 32'h0};   // PDDIR, PDTSEL, PDEN
			default: wmask = '0;
		endcase
	endfunction
	wire [64:0] wm = wmask(widx);
	wire        known = wm[64];
	wire [31:0] mval = (wdata & wm[63:32]) | wm[31:0];

	// ---------------------------------------------------------------- storage (reads back what was written)
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] store [0:2047];
	logic [31:0] store_q;
	always_ff @(posedge clk) begin
		if (req && we && known) store[widx] <= mval;
		store_q <= store[widx];
	end

	// ---------------------------------------------------------------- the interrupt controller
	logic [21:0] istnrm;
	logic [27:0] isterr;
	logic [21:0] iml2n, iml4n, iml6n;
	logic [3:0]  iml2x, iml4x, iml6x;
	logic [27:0] iml2e, iml4e, iml6e;
	wire  [3:0]  istext = ext_lvl;
	wire         rl6 = |(istnrm & iml6n) || |(istext & iml6x) || |(isterr & iml6e);
	wire         rl4 = |(istnrm & iml4n) || |(istext & iml4x) || |(isterr & iml4e);
	wire         rl2 = |(istnrm & iml2n) || |(istext & iml2x) || |(isterr & iml2e);
	always_ff @(posedge clk) irl <= rl6 ? 4'd9 : rl4 ? 4'd11 : rl2 ? 4'd13 : 4'd15;
	assign dbg = {|isterr, |istext, rl6, rl4, rl2, 5'd0, istnrm,
		istext, iml6x, 2'd0, iml6n, 10'd0, iml4n, 10'd0, iml2n,
		c2dst, mdst, gdst, adst, mden, gden, aden, pdst, sdst, e1st, e2st, ddst, iml4x, iml2x, isterr[11:0]};

	// ---------------------------------------------------------------- the DMA starts and status
	logic c2dst, mdst, gdst, adst, mden, gden, aden, pdst, sdst, e1st, e2st, ddst;
	wire wr = req && we;
	wire wr1 = wr && wdata[0];
	assign c2d_start = wr1 && widx == W_C2DST && !c2dst;
	assign md_start  = wr1 && widx == W_MDST && mden && !mdst;
	assign gd_start  = wr1 && widx == W_GDST && gden && !gdst;
	assign ad_start  = wr1 && widx == W_ADST && aden && !adst;
	assign sfres     = wr && widx == W_SFRES && wdata[15:0] == 16'h7611;

	always_ff @(posedge clk) begin
		if (rst) begin
			istnrm <= '0; isterr <= '0;
			iml2n <= '0; iml4n <= '0; iml6n <= '0; iml2x <= '0; iml4x <= '0; iml6x <= '0;
			iml2e <= '0; iml4e <= '0; iml6e <= '0;
			c2dstat <= 32'h10000000; c2dlen <= '0; c2dst <= 1'b0;
			mdstar <= '0; mden <= 1'b0; mdst <= 1'b0;
			gdstar <= '0; gdlen <= '0; gddir <= 1'b0; gden <= 1'b0; gdst <= 1'b0;
			adstag <= '0; adstar <= '0; adlen <= '0; addir <= 1'b0; aden <= 1'b0; adst <= 1'b0;
			pdst <= 1'b0; sdst <= 1'b0; e1st <= 1'b0; e2st <= 1'b0; ddst <= 1'b0;
			lmmode0 <= 1'b0; lmmode1 <= 1'b0; mmsel <= 1'b0;
		end else begin
			// status: set by the sources, cleared by writing 1s (a source in the same clock wins)
			istnrm <= (wr && widx == W_ISTNRM ? istnrm & ~wdata[21:0] : istnrm) | nrm_ev |
			          {2'b00, c2d_done, 3'd0, ad_done, gd_done, 1'b0, md_done, 12'd0};   // 19, 15, 14, 12
			isterr <= (wr && widx == W_ISTERR ? isterr & ~wdata[27:0] : isterr) | err_ev;
			if (wr) case (widx)
				W_IML2NRM: iml2n <= wdata[21:0];
				W_IML2EXT: iml2x <= wdata[3:0];
				W_IML2ERR: iml2e <= wdata[27:0];
				W_IML4NRM: iml4n <= wdata[21:0];
				W_IML4EXT: iml4x <= wdata[3:0];
				W_IML4ERR: iml4e <= wdata[27:0];
				W_IML6NRM: iml6n <= wdata[21:0];
				W_IML6EXT: iml6x <= wdata[3:0];
				W_IML6ERR: iml6e <= wdata[27:0];
				W_C2DSTAT: c2dstat <= mval;
				W_C2DLEN:  c2dlen <= mval;
				W_MDSTAR:  mdstar <= mval;
				W_MDEN:    mden <= wdata[0];
				W_GDSTAR:  gdstar <= mval;
				W_GDLEN:   gdlen <= mval;
				W_GDDIR:   gddir <= wdata[0];
				W_GDEN:    gden <= wdata[0];
				W_ADSTAG:  adstag <= mval;
				W_ADSTAR:  adstar <= mval;
				W_ADLEN:   adlen <= mval;
				W_ADDIR:   addir <= wdata[0];
				W_ADEN:    aden <= wdata[0];
				W_LMMODE0: lmmode0 <= wdata[0];
				W_LMMODE1: lmmode1 <= wdata[0];
				W_MMSEL: mmsel <= wdata[0];
				default: ;
			endcase
			if (c2d_start) c2dst <= 1'b1;
			if (c2d_done) begin c2dst <= 1'b0; c2dlen <= '0; c2dstat <= c2dstat_end; end
			if (md_start) mdst <= 1'b1;
			if (md_done || md_clr) mdst <= 1'b0;
			if (gd_start) gdst <= 1'b1;
			if (gd_done) gdst <= 1'b0;
			if (ad_start) adst <= 1'b1;
			if (ad_done) adst <= 1'b0;
		end
	end

	// ---------------------------------------------------------------- reads, the clock after the request
	logic [10:0] ridx;
	logic        rreq;
	always_ff @(posedge clk) begin
		ack  <= req && !rst;
		rreq <= req && !we;
		ridx <= widx;
	end
	wire [64:0] rwm = wmask(ridx);
	wire        rknown = rwm[64];
	always_comb begin
		case (ridx)
			W_ISTNRM:  rdata = {|isterr, |istext, 8'd0, istnrm};
			W_ISTEXT:  rdata = {28'd0, istext};
			W_ISTERR:  rdata = {4'd0, isterr};
			W_C2DSTAT: rdata = c2dstat;
			W_C2DLEN:  rdata = c2dlen;
			W_C2DST:   rdata = {31'd0, c2dst};
			W_MDST:    rdata = {31'd0, mdst};
			W_GDST:    rdata = {31'd0, gdst};
			W_ADST:    rdata = {31'd0, adst};
			W_PDST:    rdata = {31'd0, pdst};
			W_SDST:    rdata = {31'd0, sdst};
			W_E1ST:    rdata = {31'd0, e1st};
			W_E2ST:    rdata = {31'd0, e2st};
			W_DDST:    rdata = {31'd0, ddst};
			W_SBREV:   rdata = 32'h0000000B;
			W_G2ID:    rdata = 32'h00000012;
			W_TFREM:   rdata = 32'h00000008;
			W_FFST:    rdata = 32'd0;
			default:   rdata = rknown ? store_q : 32'd0;
		endcase
		if (!rreq) rdata = 32'd0;
	end
endmodule
`default_nettype wire
