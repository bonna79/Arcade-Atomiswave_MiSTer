// holly_pvr.sv: the PowerVR2 as the game sees it, around the lean 2D renderer (aw2d_lb, aw2d_core, aw2d_fbw,
// aw2d_scanout). After Flycast's pvr_regs.cpp, spg.cpp, ta.cpp and Renderer_if.cpp:
//
// Registers (aw_bus dev 2, 0x005F8000-0x005F9FFF): what is written reads back (a block RAM), but ID 0x17FD11DB,
// REVISION 0x11, SPG_STATUS (made here), and the registers the logic needs in flip-flops (Flycast's reset values).
// Palette writes go to the tile core's palette as well. TA_LIST_INIT (bit 31) starts a picture, STARTRENDER renders.
//
// The sync generator: a scanline counter as Flycast's: SPG_LOAD.vcount + 1 lines, each (hcount + 1) pixels at 13.5 MHz
// (half that in interlace), kept in step with the scan-out (set to SPG_VBLANK.vstart at the scan-out's vertical blank).
// On reaching SPG_VBLANK_INT's two lines it raises vblank-in and vblank-out (ISTNRM 3, 4); SPG_HBLANK_INT mode 0 the
// hblank interrupt (5) at its line, mode 2 every line. SPG_STATUS: scanline, the field (toggled at line 0 in
// interlace), bit 13 set from SPG_VBLANK.vstart to vbend.
//
// The tile accelerator: the words the CPU writes (aw_bus, in 32-byte blocks) and the CH2 DMA's stream go to the list
// builder, a block at a time. Four list buffers: TA_LIST_INIT finishes the picture still being built (a game may render
// it after the next one is begun) and builds into a buffer that is neither shown nor waiting to be shown, keyed by
// TA_ISP_BASE[23:20] (Flycast's TA context); an end-of-list word raises its list's interrupt (ISTNRM 7,
// 8, 9, 10, 21). STARTRENDER finds the buffer keyed by PARAM_BASE[23:20], finishes its lists if they are still being
// built, reads the background's colour (ISP_BACKGND_T's polygon in video memory over the 32-bit path, as FillBGP), and
// biases the background's depth as FillBGP (bg_bias.sv), and makes it the one to show from the next vertical blank; render done (ISTNRM 0, 1, 2) is raised after Flycast's delay
// A STARTRENDER with FB_W_SOF1 bit 24 set renders to a texture: that picture is not shown but drawn once, both row
// parities, into video memory (aw2d_rttw.sv: FB_W_SOF1, FB_W_LINESTRIDE, FB_W_CTRL's pack mode, FB_X/Y_CLIP's maxima)
// as soon as no drawing runs and the texture copy is up to date, between the fields' drawings.
// (450,000 SH-4 clocks plus 100 a byte of the lists, at most 1,500,000), whatever the drawing does.
// Drawing: at each vertical blank of the scan-out the shown buffer is drawn into the frame buffer, one field (as the frame
// player, aw2d_sys.sv): in 480i the rows of the field just shown, in 240p into the other row parity.
//
// Pictures the CPU draws itself (the BIOS's logo, test and error screens): while nothing has been rendered for four
// fields and FB_R_CTRL's read-out is on, the frame buffer FB_R_SOF1/2 points at in video memory (FB_R_SIZE, FB_R_CTRL's
// 0555, 565 or 0888) is copied into the scan-out's frame buffer at each vertical blank instead of drawing.
//
// DDR3 masters: 0 scan-out, 1 frame-buffer writes, 2 texture reads, 3 list writes, 4 list reads, 5 the background read
// and the copy's reads, 6 the copy's writes.
`default_nettype none
module holly_pvr
	import aw_pkg::*;
#(
	parameter int TAF_LB = 6,                 // the TA FIFO's DDR3 bursts: 2^TAF_LB beats (ta_fifo.sv; below)
	parameter logic [25:0] TEX_BASE = VRAM_BASE    // where the renderer reads textures: video memory, or its copy (vram_snap.sv)
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        rst_video,      // the scan-out alone: sync and the frame buffer's picture go on while rst is held
	input  logic        p240,
	input  logic        swap,
	input  logic        filt,
	input  logic        flip,               // the picture turned 180 degrees (aw2d_scanout.sv)
	input  logic        elastic,            // the vblank-in interrupt waits for a scene still being sent (below)
	input  logic        ta_late,            // the end-of-list interrupts as before 2026-12-10 (below; a debug switch)
	input  logic        spg_fast,       // simulation only: the sync generator's lines two pixels long (the BIOS's waits pass)
	// a light gun (holly_maple.sv), as Flycast's read_lightgun_position and spg_line_sched
	input  logic        lg_set,         // aimed at (lg_x, lg_y) of 640 x 480, or off the screen
	input  logic        lg_off,
	input  logic [9:0]  lg_x,
	input  logic [8:0]  lg_y,
	input  logic        lg_t15,         // the game's gun library takes the 15 kHz table in every mode (below)
	input  logic        lg_tc,          // the game's own default calibration instead (Sega Clay Challenge, below)
	output logic        lg_mdclr,       // SB_MDST cleared: at the aimed line, or at vblank-in
	output logic        lg_vbo,         // vblank-out raised

	// registers
	input  logic        r_req,
	input  logic        r_we,
	input  logic [12:0] r_addr,
	input  logic [31:0] r_wdata,
	output logic        r_ack,
	output logic [31:0] r_rdata,

	// the TA FIFO: the CPU's words (aw_bus), the CH2 DMA's stream
	input  logic        tw_valid,
	output logic        tw_ready,
	input  logic [31:0] tw_data,
	input  logic        tw_last,
	input  logic        c2_valid,
	output logic        c2_ready,
	input  logic [31:0] c2_data,

	output logic [21:0] nrm_ev,         // Holly's ISTNRM sources (pulses)
	output logic        snap_flip,      // a STARTRENDER was taken: video memory's writes from here on are the next picture's
	output logic        snap_req,       // its picture was handed over to be shown: the textures' copy is brought up to date
	input  logic        snap_busy,      // ... and no drawing starts until it is
	input  logic        snap_merge,     // the copy pass owed or running takes writes made after STARTRENDER too
	output logic        snap_hold,      // a drawing runs: the copy stays as it is

	output logic        ce_pix,
	output logic        hblank,
	output logic        vblank,
	output logic        hsync,
	output logic        vsync,
	output logic        field,
	output logic [23:0] rgb,

	output logic [6:0]        m_rd,
	output logic [6:0]        m_we,
	output logic [6:0][25:0]  m_addr,
	output logic [6:0][7:0]   m_burst,
	output logic [6:0][63:0]  m_wdata,
	output logic [6:0][7:0]   m_be,
	input  logic [6:0]        m_busy,
	input  logic [6:0]        m_rvalid,
	input  logic [63:0]       m_rdata,

	output logic [127:0] dbg,
	output logic [1:0]   dbg_tw,        // debug: the TA's input waits this clock: the FIFO full, the picture's hand-off
	output logic [39:0]  dbg_ta         // simulation: {list start, end of list, its list, CPU word, CH2 word, sink, word}
);
	// ---------------------------------------------------------------- registers
	localparam logic [10:0]
		A_ID = 11'h000, A_REVISION = 11'h001, A_SOFTRESET = 11'h002, A_STARTRENDER = 11'h005, A_PARAM_BASE = 11'h008,
		A_FB_R_CTRL = 11'h011, A_VO_CONTROL = 11'h03A, A_ISP_BACKGND_D = 11'h022, A_ISP_BACKGND_T = 11'h023, A_FPU_SHAD_SCALE = 11'h01D,
		A_SPG_TRIGGER_POS = 11'h031, A_SPG_HBLANK_INT = 11'h032, A_SPG_VBLANK_INT = 11'h033, A_SPG_CONTROL = 11'h034, A_SPG_LOAD = 11'h036,
		A_SPG_VBLANK = 11'h037, A_PAL_RAM_CTRL = 11'h042, A_SPG_STATUS = 11'h043, A_TA_ISP_BASE = 11'h04A,
		A_TA_ITP_CURRENT = 11'h04E, A_TA_LIST_INIT = 11'h051, A_TA_NEXT_OPB = 11'h04D, A_TA_NEXT_OPB_INIT = 11'h059,
		A_FB_R_SOF1 = 11'h014, A_FB_R_SOF2 = 11'h015, A_FB_R_SIZE = 11'h017, A_FB_W_SOF1 = 11'h018,
		A_FB_W_CTRL = 11'h012, A_FB_W_LINESTRIDE = 11'h013, A_FB_X_CLIP = 11'h01A, A_FB_Y_CLIP = 11'h01B,
		A_REGION_BASE = 11'h00B, A_FPU_PARAM_CFG = 11'h01F, A_ISP_FEED_CFG = 11'h026, A_FOG_COL_RAM = 11'h02C,
		A_FOG_DENSITY = 11'h02E;
	// Who sorts a picture's translucent polygons (Flycast's getRegionSettings): with the short region entries
	// (FPU_PARAM_CFG bit 21 clear) ISP_FEED_CFG bit 0, else bit 29 of the region array's first entry that has a list
	// (the first may be a dummy with none). Set: the game sends them in drawing order and the core must not sort
	// (Dirty Pigskin Football, alone of the games profiled: its guide panel is sent before its text, both nearer
	// than everything, and sorted by depth the panel covered the text).
	logic [22:0] region_base;
	logic        rg_type2, feed_presort;
	logic        copy_mode, fc_reading, fc_rd, bg_req, bg_out;   // the frame-buffer copy (below)
	logic [25:0] fc_raddr;
	logic [7:0]  fc_rburst;
	logic [31:0] fb_r_ctrl, fb_r_sof1, fb_r_sof2, fb_r_size;
	// VO_CONTROL.blank_video (set at reset, as the chip's 0x108): the picture is black while it is set. The games set
	// it while they start and load, with FB_R_SOF left on memory they are filling: without it the board showed that
	// (a grey and yellow garbage picture after the BIOS's notice, builds d to f)
	logic        vo_blank;
	logic [23:0] sc_rgb;
	assign rgb = vo_blank ? 24'd0 : sc_rgb;
	logic [22:0] fb_w_sof1;
	logic        fb_w_tex;           // FB_W_SOF1 bit 24: the picture goes into texture memory (render to texture)
	logic [31:0] fb_w_ctrl;
	logic [8:0]  fb_w_stride;        // FB_W_LINESTRIDE, beats a row
	logic [10:0] fb_x_max;
	logic [9:0]  fb_y_max;
	logic [31:0] param_base, isp_backgnd_d, isp_backgnd_t, fpu_shad_scale, spg_hblank_int, spg_vblank_int, spg_control,
		spg_load, spg_vblank, ta_isp_base;
	logic [1:0]  pal_ctrl;
	// TA_ITP_CURRENT, the TA's parameter write pointer: TA_ISP_BASE from a TA_LIST_INIT on (Flycast's pvr_regs.cpp; the
	// core's lists are not in VRAM, so it does not move on). The Sega PVR library puts a picture's background plane at
	// it: read as 0, a program alternating two TA regions took every other background from the wrong place, so its
	// picture flashed (2026-12-04)
	logic [23:0] ta_itp;
	wire  [10:0] ri = r_addr[12:2];

	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] store [0:2047];
	logic [31:0] store_q;
	logic        rd_pend;
	logic [10:0] rd_i;
	logic        startrender, list_init;
	logic        pal_we;                // to the tile core's palette: the copy made when a picture is handed over
	logic [9:0]  pal_waddr;
	logic [31:0] pal_wdata;
	logic        plw_we;                // the CPU's write, into the palette as the CPU has it
	logic        flw_we;                // and into the fog's (FOG_TABLE 0..127, FOG_COL_RAM 128, FOG_DENSITY 129)
	logic [7:0]  flw_addr;
	logic [23:0] flw_data;
	logic        fog_we;                // to the tile core's, with the palette
	logic [7:0]  fog_waddr;
	logic [23:0] fog_wdata;
	logic [9:0]  plw_addr;
	logic [31:0] plw_data;
	logic [1:0]  pal_ctrl_r;
	logic        pal_busy;
	logic [9:0]  scanline;
	logic        fieldnum, vflag;
	logic [2:0]  ev_spg;                // vblank in, vblank out, hblank
	logic [21:0] ev_ta;                 // render done, the list ends
	assign nrm_ev = ev_ta | {16'd0, ev_spg, 3'd0};
	always_ff @(posedge clk)
	begin
		r_ack <= 1'b0;
		startrender <= 1'b0;
		list_init <= 1'b0;
		plw_we <= 1'b0;
		flw_we <= 1'b0;
		rd_pend <= 1'b0;
		store_q <= store[ri];
		if (r_req && r_we)
		begin
			store[ri] <= r_wdata;
			r_ack <= 1'b1;
			case (ri)
				A_STARTRENDER: startrender <= 1'b1;
				A_PARAM_BASE: param_base <= r_wdata;
				A_ISP_BACKGND_D: isp_backgnd_d <= r_wdata;
				A_ISP_BACKGND_T: isp_backgnd_t <= r_wdata;
				A_REGION_BASE: region_base <= {r_wdata[22:2], 2'd0};
				A_FPU_PARAM_CFG: rg_type2 <= r_wdata[21];
				A_ISP_FEED_CFG: feed_presort <= r_wdata[0];
				A_FPU_SHAD_SCALE: fpu_shad_scale <= r_wdata;
				A_SPG_HBLANK_INT: spg_hblank_int <= r_wdata & 32'h03FF_33FF;
				A_SPG_VBLANK_INT: spg_vblank_int <= r_wdata;
				A_SPG_CONTROL: spg_control <= r_wdata;
				A_SPG_LOAD: spg_load <= r_wdata;
				A_SPG_VBLANK: spg_vblank <= r_wdata;
				A_PAL_RAM_CTRL: pal_ctrl <= r_wdata[1:0];
				A_TA_ISP_BASE: ta_isp_base <= r_wdata;
				A_FB_R_CTRL: fb_r_ctrl <= r_wdata;
				A_VO_CONTROL: vo_blank <= r_wdata[3];
				A_FB_R_SOF1: fb_r_sof1 <= r_wdata;
				A_FB_R_SOF2: fb_r_sof2 <= r_wdata;
				A_FB_R_SIZE: fb_r_size <= r_wdata;
				A_FB_W_SOF1: begin fb_w_sof1 <= r_wdata[22:0]; fb_w_tex <= r_wdata[24]; end
				A_FB_W_CTRL: fb_w_ctrl <= r_wdata;
				A_FB_W_LINESTRIDE: fb_w_stride <= r_wdata[8:0];
				A_FB_X_CLIP: fb_x_max <= r_wdata[26:16];
				A_FB_Y_CLIP: fb_y_max <= r_wdata[25:16];
				A_TA_LIST_INIT: begin list_init <= r_wdata[31]; if (r_wdata[31]) ta_itp <= ta_isp_base[23:0]; end
				default: ;
			endcase
			if (ri[10])                                     // the palette, 0x1000-0x1FFF
			begin
				plw_we <= 1'b1; plw_addr <= ri[9:0]; plw_data <= r_wdata;
			end
			if (ri[10:7] == 4'b0001 || ri == A_FOG_COL_RAM || ri == A_FOG_DENSITY)   // FOG_TABLE 0x200-0x3FC
			begin
				flw_we <= 1'b1; flw_addr <= ri[10:7] == 4'b0001 ? {1'b0, ri[6:0]} : {7'b1000000, ri == A_FOG_DENSITY};
				flw_data <= ri == A_FOG_COL_RAM ? r_wdata[23:0] : {8'd0, r_wdata[15:0]};
			end
		end
		else if (r_req)
		begin
			rd_pend <= 1'b1; rd_i <= ri;
		end
		if (rd_pend)
		begin
			r_ack <= 1'b1;
			case (rd_i)
				A_ID: r_rdata <= 32'h17FD_11DB;
				A_REVISION: r_rdata <= 32'h0000_0011;
				A_SPG_STATUS: r_rdata <= {18'd0, vflag, 1'b0, 1'b0, fieldnum, scanline};
				A_PARAM_BASE: r_rdata <= param_base;
				A_ISP_BACKGND_D: r_rdata <= isp_backgnd_d;
				A_ISP_BACKGND_T: r_rdata <= isp_backgnd_t;
				A_SPG_TRIGGER_POS: r_rdata <= {6'd0, lg_tline, 6'd0, lg_tpos};
				A_SPG_HBLANK_INT: r_rdata <= spg_hblank_int;
				A_SPG_VBLANK_INT: r_rdata <= spg_vblank_int;
				A_SPG_CONTROL: r_rdata <= spg_control;
				A_SPG_LOAD: r_rdata <= spg_load;
				A_SPG_VBLANK: r_rdata <= spg_vblank;
				A_PAL_RAM_CTRL: r_rdata <= {30'd0, pal_ctrl};
				A_TA_ISP_BASE: r_rdata <= ta_isp_base;
				A_TA_ITP_CURRENT: r_rdata <= {8'd0, ta_itp};
				default: r_rdata <= store_q;
			endcase
		end
		if (rst)
		begin
			// Flycast's Regs_Reset
			param_base <= '0; isp_backgnd_d <= '0; isp_backgnd_t <= '0; fpu_shad_scale <= '0;
			region_base <= '0; rg_type2 <= 1'b0; feed_presort <= 1'b0;
			spg_hblank_int <= 32'h031D_0000; spg_vblank_int <= 32'h0015_0104; spg_control <= '0;
			spg_load <= 32'h0106_0359; spg_vblank <= 32'h0150_0104; pal_ctrl <= '0; ta_isp_base <= '0; ta_itp <= '0;
			vo_blank <= 1'b1;
			fb_r_ctrl <= '0; fb_r_sof1 <= '0; fb_r_sof2 <= '0; fb_r_size <= '0; fb_w_tex <= 1'b0;
			fb_w_ctrl <= '0; fb_w_stride <= '0; fb_x_max <= '0; fb_y_max <= '0;
			r_ack <= 1'b0;
		end
	end

	// ---------------------------------------------------------------- the scan-out and the sync generator
	logic        vbl_start, vb_open, fld, sc_late, sc_flt, dpar, wpar;
	logic        built_p240;
	logic [24:0] sc_addr;
	aw2d_scanout u_scan (
		.clk, .rst(rst_video), .fb_base(25'd0), .p240(built_p240), .swap, .filt, .flip, .dpar, .vbl_start, .vb_open, .fld, .late(sc_late),
		.flt(sc_flt), .ce_pix, .hblank, .vblank, .hsync, .vsync, .field, .rgb(sc_rgb),
		.mem_rd(m_rd[0]), .mem_addr(sc_addr), .mem_burst(m_burst[0]), .mem_busy(m_busy[0]), .mem_rvalid(m_rvalid[0]),
		.mem_rdata(m_rdata)
	);
	assign m_addr[0] = FB_BASE + {1'b0, sc_addr};
	assign m_we[0] = 1'b0; assign m_wdata[0] = '0; assign m_be[0] = 8'hFF;

	logic [10:0] spx;                   // pixel ticks into the scanline
	// a line is SPG_LOAD.hcount + 1 pixel clocks, the pixel clock 13.5 MHz (FB_R_CTRL.vclk_div 0) or 27 MHz (1: the
	// Atomiswave's own 31 kHz mode, 525 lines a field), half that interlaced: in ce_pix (13.5 MHz) ticks
	wire  [10:0] line_len = spg_fast ? 11'd2 : (spg_control[4] || fb_r_ctrl[23]) ? {1'b0, spg_load[9:1]} + 11'd1
		: {1'b0, spg_load[9:0]} + 11'd1;
	logic [9:0]  nxt, dvb;
	// The elastic vblank (an OSD option from 2026-12-09, always on since 12-10: the owner played with it on in the
	// slow games and the full-speed ones and found only the gain; `elastic` is low at the top level when the OSD says Off, and in Auto for the games whose header has bit 4: Metal Slug 6, Dirty Pigskin, NeoGeo Battle Coliseum and Extreme Hunting; the other gun games have it since 2026-12-19). The games write STARTRENDER in their vblank-in interrupt, for
	// the scene whose lists were complete by then (Dolphin Blue's register log): a scene that takes the CPU 1.4 fields
	// is complete 0.4 fields after a vblank, and the game idles 0.6 fields to the next one, so 1.01 fields of work
	// cost 2. With the option the vblank-in interrupt (and a vblank-out due behind it) waits while a scene is being
	// sent: a list open in the list builder, words in the FIFO or at the input, or any of those within the last
	// 32,768 clocks (0.4 ms: the gap between two lists). It is raised when that ends, so the game's frame takes what
	// its work takes; the scan-out and the counter (SPG_STATUS) keep the screen's time. A vblank-in line reached while
	// one waits is merged into it; at the third the waiting one is raised anyway and nothing more waits until the
	// tile accelerator has been quiet once (a game that leaves a list open runs as without the option).
	logic        lb_open;
	logic [15:0] ev_q;                  // clocks until the tile accelerator counts as quiet
	logic        vbi_pend, vbo_pend, ev_off;
	logic [1:0]  vbi_n;
	logic [13:0] vbo_q;                 // a vblank-out held behind the vblank-in: clocks until it follows
	// The blanks merged into a waiting vblank-in are owed, and raised one by one behind it (2026-12-31). Demolish Fist
	// counts the interrupts, two a picture: a picture ready 2.0 fields after the last one got one interrupt for two
	// blanks, did not go on, and stood for the next blank, a third field (the board's log: the CPU in its wait loop at
	// the second blank in 354 of 534 pictures of three fields).
	logic [1:0]  vbi_owe;
	logic        ev_owed;               // this vblank-in is an owed one: the light gun's aim is not taken back by it
	// (its synchronous model and the numbers: a picture of 2.0 to 2.15 fields of work took 3.0, now 2.0 to 2.2)
	wire  owe_go = (vbo_q == 14'd1) && !vbo_pend && !vbi_pend && vbi_owe != 2'd0;
	wire  ev_quiet = (ev_q == '0);
	wire  ev_open;
	always_comb nxt = (scanline == spg_load[25:16]) ? 10'd0 : scanline + 10'd1;
	// The light gun: an aim sets the line the gun sees its spot on and the dot; on reaching that line SPG_TRIGGER_POS
	// takes both and SB_MDST is cleared. Off the screen, or the line not reached, vblank-in clears SB_MDST and
	// SPG_TRIGGER_POS stays. The same place twice reads as off the screen in the games, so the line's and the dot's
	// lowest bits change from one aim to the next (Flycast: Sega Clay Challenge needs both).
	// Line and dot are what the games' own gun library takes for the aimed place: all five games carry its factory
	// tables, three points a coordinate (left/top edge, centre, right/bottom edge of the picture) turning the register
	// into a place by straight lines between them. The 31 kHz table (dot 409, 695, 1013 for x 0, 320, 640; line 82, 300,
	// 519 for y 0, 240, 480) serves the library's 31 kHz mode, the 15 kHz table (dot 295, 620, 891 for x 8, 320, 632;
	// line 45, 152, 254 for y 32, 240, 448) its 15 kHz modes. The core's games run in 31 kHz mode (PDTRA: a VGA cable),
	// where Ranger Mission and Sports Shooting USA take the 31 kHz table; Extreme Hunting 1 and 2 and Sega Clay Challenge
	// have an older library that takes the 15 kHz table in every mode (lg_t15: the header's bit 3). Flycast's place
	// (y, halved when interlaced, plus vblank-out's line; x + 286) missed both: up and left on the first, far down on the
	// second. Sega Clay Challenge sets the library's tables to its own calibration (its GUN ADJUST menu; read on the
	// owner's MiSTercade, 2026-12-16): until adjusted the default, for the 31 kHz mode one dot and one line a pixel from
	// the centre's dot 531 and line 295 (the 15 kHz default's centre 502, 141), so dot 211, 531, 851 for x 0, 320, 640
	// and line 55, 295, 535 for y 0, 240, 480 (lg_tc: the header's bit 5; the bottom ten lines are past the counter's
	// 525 and read as off the screen). With the 15 kHz table its shots landed up and right of the aim.
	// Two clocks after the aim: the distance from the centre, times the slope on that side (/ 1024).
	logic [9:0]  lg_line, lg_hpos, lg_tline, lg_tpos, lg_sl;
	logic        lg_on, lg_pend;
	logic [1:0]  lg_flip;
	logic [1:0]  lg_calc;               // the aim's place being worked out: 2, then 1
	logic        lg_xl, lg_yl;          // left of / above the centre
	logic [1:0]  lg_t;                  // the table: 0 the 31 kHz, 1 the 15 kHz, 2 Sega Clay Challenge's own
	wire  [9:0]  lg_cx = lg_t[1] ? 10'd531 : lg_t[0] ? 10'd620 : 10'd695;
	wire  [9:0]  lg_cy = lg_t[1] ? 10'd295 : lg_t[0] ? 10'd152 : 10'd300;
	logic [8:0]  lg_dx;
	logic [7:0]  lg_dy;
	logic [19:0] lg_px;
	logic [17:0] lg_py;
	assign lg_vbo = ev_spg[1];
	always_ff @(posedge clk)
	begin
		lg_mdclr <= 1'b0;
		lg_sl <= scanline;
		if (lg_on && scanline != lg_sl && scanline == lg_line)
		begin
			lg_tline <= lg_line; lg_tpos <= lg_hpos;
			lg_on <= 1'b0; lg_pend <= 1'b0; lg_mdclr <= 1'b1;
		end
		if (ev_spg[0] && !ev_owed && lg_pend) begin lg_pend <= 1'b0; lg_mdclr <= 1'b1; end
		if (lg_calc == 2'd2)
		begin
			lg_px <= 20'(lg_dx) * (lg_t[1] ? 20'd1024 : lg_t[0] ? (lg_xl ? 20'd1067 : 20'd889) : (lg_xl ? 20'd915 : 20'd1018));
			lg_py <= 18'(lg_dy) * (lg_t[1] ? 18'd1024 : lg_t[0] ? (lg_yl ? 18'd527 : 18'd502) : (lg_yl ? 18'd930 : 18'd934));
			lg_calc <= 2'd1;
		end
		if (lg_calc == 2'd1)
		begin
			lg_line <= (lg_yl ? lg_cy - {2'd0, lg_py[17:10]} : lg_cy + {2'd0, lg_py[17:10]})
				^ {9'd0, lg_flip[1]};
			lg_hpos <= (lg_xl ? lg_cx - lg_px[19:10] : lg_cx + lg_px[19:10])
				^ {9'd0, lg_flip[0]};
			lg_flip <= lg_flip + 2'd1;
			lg_on <= 1'b1;
			lg_calc <= 2'd0;
		end
		if (lg_set)
		begin
			lg_pend <= 1'b1;
			lg_on <= 1'b0;
			lg_calc <= lg_off ? 2'd0 : 2'd2;
			lg_xl <= lg_x < 10'd320; lg_dx <= 9'(lg_x < 10'd320 ? 10'd320 - lg_x : lg_x - 10'd320);
			lg_yl <= lg_y < 9'd240;  lg_dy <= 8'(lg_y < 9'd240 ? 9'd240 - lg_y : lg_y - 9'd240);
			lg_t <= lg_tc ? 2'd2 : {1'b0, spg_control[4] | lg_t15};
		end
		if (rst) begin lg_on <= 1'b0; lg_pend <= 1'b0; lg_calc <= '0; lg_tline <= '0; lg_tpos <= '0; lg_flip <= '0; end
	end
	// how far the counter is past SPG_VBLANK.vstart (modulo the lines)
	always_comb dvb = (scanline >= spg_vblank[9:0]) ? scanline - spg_vblank[9:0] : scanline + spg_load[25:16] + 10'd1 - spg_vblank[9:0];
	wire in_step = dvb >= spg_load[25:16] - 10'd3;    // one to four lines before it
	always_ff @(posedge clk)
	begin
		logic [1:0] owe_n;
		owe_n = vbi_owe;
		ev_spg <= 3'd0;
		ev_owed <= 1'b0;
		// the scan-out's vertical blank: its fields are 263 and 262 lines, the counter's 262.5, so in the 31 kHz mode the
		// counter's place at the blank changes by a line from one field to the next. SPG_VBLANK.vstart, where the
		// vblank-in interrupt comes, has to fall on the same side of the blank in every field: right at it, STARTRENDER
		// (written in that interrupt) came after one blank and before the next, two between two blanks and then none,
		// and every second picture of a 60 a second game was never shown, for as long as it ran (half of the starts,
		// Dolphin Blue on the board, 2026-12-30). So the counter is kept one to four lines before vstart, else it is
		// set to three before it.
		if (vbl_start && !in_step && !spg_fast)
		begin
			scanline <= (spg_vblank[9:0] < 10'd3) ? spg_vblank[9:0] + spg_load[25:16] - 10'd2 : spg_vblank[9:0] - 10'd3;
			spx <= line_len - 11'd1;
		end
		else if (ce_pix)
		begin
			if (spx + 11'd1 >= line_len)
			begin
				spx <= '0;
				scanline <= nxt;
				if (nxt == spg_vblank_int[9:0])
				begin
					if (vbi_pend)
					begin
						vbi_n <= vbi_n + 2'd1;
						if (!(&vbi_owe)) owe_n = owe_n + 2'd1;
						if (vbi_n == 2'd2) begin ev_spg[0] <= 1'b1; vbi_pend <= 1'b0; ev_off <= 1'b1; vbo_q <= '1; end
					end
					// (the owed ones still going out: this one behind them)
					else if (vbi_owe != 2'd0) begin if (!(&vbi_owe)) owe_n = owe_n + 2'd1; end
					else if (elastic && !ev_quiet && !ev_off) begin vbi_pend <= 1'b1; vbi_n <= 2'd0; end
					else ev_spg[0] <= 1'b1;
				end
				if (nxt == spg_vblank_int[25:16])
				begin
					if (vbi_pend) vbo_pend <= 1'b1;
					else begin ev_spg[1] <= 1'b1; vbo_q <= (vbi_owe != 2'd0) ? '1 : '0; vbo_pend <= 1'b0; end
				end
				if (nxt == spg_vblank[9:0]) vflag <= 1'b1;
				if (nxt == spg_vblank[25:16]) vflag <= 1'b0;
				if (spg_hblank_int[13:12] == 2'd2 || (spg_hblank_int[13:12] == 2'd0 && nxt == spg_hblank_int[9:0]))
					ev_spg[2] <= 1'b1;
				if (nxt == 10'd0) fieldnum <= spg_control[4] ? !fieldnum : 1'b0;
			end
			else
				spx <= spx + 11'd1;
		end
		ev_q <= ev_open ? 16'h8000 : ev_quiet ? 16'd0 : ev_q - 16'd1;
		if (ev_quiet) ev_off <= 1'b0;
		if (vbi_pend && (ev_quiet || !elastic))
		begin
			ev_spg[0] <= 1'b1; vbi_pend <= 1'b0;
			if (vbo_pend || vbi_owe != 2'd0) vbo_q <= '1;
		end
		else if (vbo_q != '0)
		begin
			vbo_q <= vbo_q - 14'd1;
			if (vbo_q == 14'd1)
			begin
				if (vbo_pend) begin ev_spg[1] <= 1'b1; vbo_pend <= 1'b0; end
				else if (owe_go) begin ev_spg[0] <= 1'b1; ev_owed <= 1'b1; owe_n = owe_n - 2'd1; end
				if (owe_n != 2'd0) vbo_q <= '1;
			end
		end
		vbi_owe <= owe_n;
		if (rst)
		begin
			scanline <= '0; spx <= '0; fieldnum <= 1'b0; vflag <= 1'b0;
			ev_q <= '0; vbi_pend <= 1'b0; vbo_pend <= 1'b0; ev_off <= 1'b0; vbi_n <= '0; vbo_q <= '0; vbi_owe <= '0;
		end
	end

	// ---------------------------------------------------------------- the TA stream into the list builder
	logic        lb_start, lb_finish, lb_done, lb_done_raw, ta_valid, ta_ready, lb_eol;
	logic [2:0]  lb_eol_list;
	logic [31:0] ta_data;
	logic        lbf_req;               // the picture's end asked for: given to the list builder (lb_finish) once the
	                                    // FIFO below is empty, no word taken for the picture meanwhile
	logic        tf_room, tf_empty;
	logic        lw_valid, lw_ready, lw_ent;
	logic [23:0] lw_addr;
	logic [63:0] lw_data;
	logic [15:0] lb_dropped;
	logic [1:0]  bb;                    // the buffer being built
	logic        building;              // a picture is being built (lb started, not finished)
	// the buffer's first word: buffers 0x100000 words (8 MB) apart, the headers, 300 tiles' entries (2.4 MB), then the
	// primitives' records, about 30,000 (Dolphin Blue's first stage wants 13,700; with 4 MB a buffer, room for 9,000,
	// the last ones drawn, its characters and meters, were left out)
	wire  [23:0] hb = {2'd0, bb, 20'd0};
	aw2d_lb u_lb (
		.clk, .rst, .start(lb_start), .p240(built_p240), .hdr_base(hb), .ent_base(hb + 24'd512),
		.rec_base(hb + 24'd512 + 24'd460800), .rec_end(hb + 24'h100000), .ta_valid(lb_tv), .ta_ready(lb_tr), .ta_data, .finish(lb_finish), .done(lb_done_raw),
		.lw_valid, .lw_addr, .lw_data, .lw_ready, .lw_ent, .dropped(lb_dropped), .eol(lb_eol), .eol_list(lb_eol_list), .lopen(lb_open)
	);
	// its words go to DDR3 through aw2d_wcomb, gathered into bursts; the lists count as built (lb_done) when the
	// last of them has gone
	logic        lb_dpend, wc_idle;
	logic [23:0] wc_addr;
	always_ff @(posedge clk)
		if (rst) lb_dpend <= 1'b0;
		else if (lb_done_raw) lb_dpend <= 1'b1;
		else if (wc_idle) lb_dpend <= 1'b0;
	assign lb_done = lb_dpend && wc_idle;
	// the entry cache tied off (i_ent low: every word through the record blocks, as before it; synthesis drops the
	// cache): its 370 ALMs went to the list builder's far corners, which fit only so (2026-12-01; renderer2d.md)
	aw2d_wcomb #(.AW(24)) u_wc (
		.clk, .rst, .i_valid(lw_valid), .i_addr(lw_addr), .i_data(lw_data), .i_ent(1'b0), .i_ready(lw_ready), .drain(lb_dpend),
		.idle(wc_idle), .m_we(m_we[3]), .m_addr(wc_addr), .m_burst(m_burst[3]), .m_wdata(m_wdata[3]), .m_be(m_be[3]),
		.m_busy(m_busy[3])
	);
	assign m_rd[3] = 1'b0;
	assign m_addr[3] = LIST_BASE + {2'd0, wc_addr};

	// a 32-byte block at a time from one source; with no picture being built the words are taken and dropped. From a
	// TA_LIST_INIT until the list builder has started the new picture the words wait: they are the new picture's (the
	// list builder may still be finishing the last one, and must not take them, nor may they be dropped)
	logic        src_c2, locked;
	logic [2:0]  c2n;                   // CH2 words of the block taken
	logic [31:0] words;                 // words given to the current picture
	logic        init_wait;             // a TA_LIST_INIT waits for the list builder to finish
	// The next picture ahead of the list builder (2026-12-10). With the FIFO taking a whole picture the game has sent
	// it, written STARTRENDER and TA_LIST_INIT and begun the next one while the list builder is still on it for most of
	// a field: those words waited (Dolphin Blue on the board: 312,000 clocks a field on average). Now a TA_LIST_INIT
	// that finds the picture before it closed (its STARTRENDER taken, or the LIST_INIT itself finishing it) opens the
	// next one at the input (ahd): its words go into the FIFO behind the last one's, and the list builder gets none
	// of them until it has been started for it (lz: none of the older words is left inside). One picture ahead: a
	// second TA_LIST_INIT waits (init2) until the first has its buffer.
	logic        in_pic;                // a picture is open at the input: its words go into the FIFO
	logic        ahd, lz, in_rst, init2;
	logic [18:0] occ, left;             // words inside the FIFO; of them the older picture's
	logic [3:0]  li_key;                // the picture ahead: its TA_ISP_BASE region and field height
	logic        li_p240;
	logic        lb_tv, lb_tr;
	wire  lb_gate = (ahd && lz) || lb_start;
	assign lb_tv = ta_valid && !lb_gate;
	assign ta_ready = lb_tr && !lb_gate;
	wire  lb_pop = lb_tv && lb_tr;
	wire  hold = list_init || (init_wait && !ahd) || init2 || lb_start || in_rst;
	wire  sel_c2 = locked ? src_c2 : (!tw_valid && c2_valid);
	wire  in_v = sel_c2 ? c2_valid : tw_valid;
	wire  sink = in_pic && !hold;
	wire  [31:0] ti_data = sel_c2 ? c2_data : tw_data;
	wire  tf_ok = tf_room;
	wire  take = in_v && !hold && (sink ? tf_ok : 1'b1);
	assign tw_ready = !sel_c2 && !hold && (sink ? tf_ok : 1'b1);
	assign dbg_tw = {in_v && hold, in_v && !hold && sink && !tf_room};
	assign c2_ready = sel_c2 && !hold && (sink ? tf_ok : 1'b1);

	// The picture's words reach the list builder through a FIFO that holds a whole picture (ta_fifo.sv: 1,024 words in
	// block memory, 262,000 in DDR3 behind them, 512 in front of the list builder). First it was 1,024 words, then
	// 4,096 (2026-12-09): the list builder takes a word only between primitives (in M_RX) and needs 130 to 175 clocks
	// a primitive, so a game that sends a picture in one go stood still behind it (a debug build counting the stores'
	// waits by cause: the Rumble Fishes' fights 240,000 to 435,000 clocks of a field's 1,351,000, Demolish Fist as
	// much, all of it "the FIFO is full"). Its DDR3 master is the frame buffer copy's (below), which waits while a
	// burst of the FIFO's is under way; the copy runs only when no picture has been drawn for four fields.
	logic         tf_active;
	logic         tf_mrd, tf_mwe;
	logic [25:0]  tf_maddr;
	logic [7:0]   tf_mburst;
	logic [63:0]  tf_mwdata;
	wire          tf_w = take && sink;
	wire          fc_wr;                // the frame buffer copy writes a row
	ta_fifo #(.FB(10), .BB(9), .RB(17 - TAF_LB), .LB(TAF_LB), .AW(26), .BASE(TAF_BASE)) u_taf (.clk, .rst,
		.w(tf_w), .w_data(ti_data), .room(tf_room), .ta_valid, .ta_ready, .ta_data, .empty(tf_empty),
		.active(tf_active), .grant(!fc_wr),
		.m_rd(tf_mrd), .m_we(tf_mwe), .m_addr(tf_maddr), .m_burst(tf_mburst), .m_wdata(tf_mwdata),
		.m_busy(m_busy[6]), .m_rvalid(m_rvalid[6]), .m_rdata);
	// The end-of-list interrupts are raised as the game's end-of-list word is taken, as the chip does, not when the
	// list builder reaches it, a picture's digestion later (up to a field and more with the FIFO above: a game that
	// waits for them before it goes on would have waited for the list builder all the same). So the parameters'
	// lengths are followed here too, as aw2d_lb's M_PCW does: 32 bytes, or 64 for a polygon's global parameter with
	// two volumes' or a textured offset intensity face (pc_g64), and for the vertices of sprites, modifier volumes and
	// textured polygons with float colours or two volumes. A simulation check below compares the two.
	logic [2:0]  ei_wi;                 // word of the 32 bytes
	logic        ei_second, ei_64;      // in a parameter's second half; the parameter has one
	logic        ei_in, ei_none, ei_v64; // a list is open; no global parameter yet in it; its vertices are 64 bytes
	logic [2:0]  ei_list;
	logic        ei_eol;
	logic [2:0]  ei_eol_list;
	wire  [2:0]  ei_para = ti_data[31:29];
	wire  [2:0]  ei_pl = ei_in ? ei_list : ti_data[26:24];
	wire         ei_g64 = ti_data[5:4] == 2'd2 && (ti_data[6] || (ti_data[3] && ti_data[2]));
	wire         ei_first = tf_w && !ei_second && ei_wi == 3'd0;
	always_ff @(posedge clk)
	begin
		ei_eol <= 1'b0;
		if (tf_w)
		begin
			ei_wi <= ei_wi + 3'd1;
			if (ei_wi == 3'd7) ei_second <= !ei_second && ei_64;
			if (ei_first)
			begin
				ei_64 <= 1'b0;
				case (ei_para)
					3'd0: begin ei_in <= 1'b0; ei_none <= 1'b1; ei_eol <= 1'b1; ei_eol_list <= ei_pl; end
					3'd4, 3'd5:
					begin
						ei_in <= 1'b1; ei_list <= ei_pl; ei_none <= 1'b0;
						if (ei_pl == 3'd1 || ei_pl == 3'd3 || ei_para == 3'd5) ei_v64 <= 1'b1;
						else
						begin
							ei_v64 <= ti_data[3] && (ti_data[5:4] == 2'd1 || ti_data[6]);
							ei_64 <= ei_g64;
						end
					end
					3'd7: ei_64 <= !ei_none && ei_v64;
					default: ;
				endcase
			end
		end
		if (rst || in_rst) begin ei_wi <= 3'd0; ei_second <= 1'b0; ei_64 <= 1'b0; ei_in <= 1'b0; ei_none <= 1'b1; ei_v64 <= 1'b0; end
	end
	wire         ta_eol = ta_late ? lb_eol : ei_eol;
	wire  [2:0]  ta_eol_list = ta_late ? lb_eol_list : ei_eol_list;
	assign ev_open = (ta_late ? lb_open || !tf_empty : ei_in) || (in_v && sink);
`ifdef VERILATOR
	// the list builder's own end-of-list words must be the same ones, in order
	logic [2:0] ec_q [0:63];
	logic [5:0] ec_w, ec_r, ec_b;       // (ec_b: where the picture ahead begins)
	always_ff @(posedge clk)
	begin
		if (ei_eol) begin ec_q[ec_w] <= ei_eol_list; ec_w <= ec_w + 6'd1; end
		if (lb_eol)
		begin
			if (ec_w == ec_r) $display("holly_pvr: the list builder's end of list %0d with none seen at the input", lb_eol_list);
			else if (ec_q[ec_r] != lb_eol_list) $display("holly_pvr: end of list %0d at the input, %0d in the list builder", ec_q[ec_r], lb_eol_list);
			ec_r <= ec_r + 6'd1;
		end
		if (in_rst) ec_b <= ec_w;
		if (lb_finish && (ahd ? ec_b : ec_w) != ec_r) $display("holly_pvr: %0d ends of list at the input the list builder has not seen", (ahd ? ec_b : ec_w) - ec_r);
		if (lb_finish) ec_r <= ahd ? ec_b : ec_w;
		if (rst) begin ec_w <= 6'd0; ec_r <= 6'd0; ec_b <= 6'd0; end
	end
`endif
	always_ff @(posedge clk)
	begin
		if (take)
		begin
			if (sink) words <= words + 32'd1;
			if (sel_c2)
			begin
				c2n <= c2n + 3'd1;
				locked <= (c2n != 3'd7);
				src_c2 <= 1'b1;
			end
			else
			begin
				locked <= !tw_last;
				src_c2 <= 1'b0;
			end
		end
		if (in_rst) words <= '0;
		if (rst) begin locked <= 1'b0; c2n <= '0; src_c2 <= 1'b0; end
	end

	// ---------------------------------------------------------------- buffers, STARTRENDER, render done
	logic [3:0]  key [0:3];             // TA_ISP_BASE[23:20] of each buffer's picture
	logic [3:0]  ready;                 // its lists are finished
	logic [1:0]  shown, pend;           // drawn at each vertical blank; to be shown from the next
	logic        have_shown, have_pend;
	// (each buffer's background colour and depth: bg_am, bg_dm, block RAM by the tile core)
	// A STARTRENDER has drawn the buffer's lists. Another one before new lists are sent draws nothing (render done is
	// still raised), as Flycast, whose STARTRENDER takes the TA context away: on the chip it would draw the old lists
	// again into the frame buffer the game is not showing. Dirty Pigskin Football asks for a render every frame while
	// it loads its demo over the title's textures for 1.3 s, with no lists sent and no buffer flip: this core, which
	// shows whatever was rendered last, showed the title with 47 rows of its background texture overwritten (the
	// owner's noise at the top, 2026-12-10).
	logic [3:0]  taken;
	logic        presort_b [0:3];       // the picture's translucent polygons are drawn as sent
	logic [2:0]  rg_k;                  // the region array's word being read: 0 to 5 of the first entry, 6 the second's first
	logic        rg_p, rg_e;            // the first entry's pre-sort bit; its lists so far all empty
	logic [31:0] bufwords [0:3];
	// render done after Flycast's delay (at 81 MHz: 182,250 clocks plus 40.5 a byte, at most 607,500), worked out when a
	// buffer's word count is kept (bufdel) and for the picture being built a clock late (wdel), so that STARTRENDER only
	// picks one
	function automatic [21:0] rdelay(input [31:0] w);
		begin
			rdelay = 22'd182250 + ((w > 32'd2600) ? 22'd425250 : 22'(w * 32'd162));
		end
	endfunction
	logic [21:0] bufdel [0:3];
	logic [21:0] wdel;
	always_ff @(posedge clk) wdel <= rdelay(words);     // (bufdel takes it too: the last word came clocks before)
	logic        ifin;                  // a TA_LIST_INIT finishes the picture still being built before it starts its own
	typedef enum logic [3:0] { T_IDLE, T_FIN, T_FINW, T_BG0, T_BG0W, T_BGT, T_BGTW, T_BG1, T_BG1W, T_BIAS, T_RG, T_RGW, T_SHOW } tst_t;
	tst_t tst;
	logic [1:0]  rb;                    // the buffer STARTRENDER asked for
	logic        rb_ok;
	logic [31:0] bg_isp;
	logic [22:0] bg_a;                  // video memory over the 32-bit path
	logic [22:0] bg_va;                 // the colour's address, while the TSP word is read
	logic        bg_usea;               // the TSP's "use alpha": else the colour's alpha is 1.0 (2026-12-05: Block
	                                    // Pong-Pong's background 00FFFFFF, its effects blended by the destination's alpha
	                                    // came out black near the walls)
	logic [21:0] rdcnt;                 // render done: clocks to go
	logic        rd_sub;                // the clock after a pending STARTRENDER is taken: its wait comes off rdcnt
	logic [21:0] pel_s;                 // that wait
	wire  [22:0] rd_diff = {1'b0, rdcnt} - {1'b0, pel_s} - 23'd1;
	logic        rd_run;
	logic        sr_pend;               // a STARTRENDER waiting for the last to be done
	logic        fw;                    // the STARTRENDER being taken waits for its lists to be finished
	logic [3:0]  rd_hold;               // render done not yet: the STARTRENDER's change of texture sets is on its way
	logic [21:0] pel;                   // clocks a waiting STARTRENDER has waited (its render done counts from its write)
	// a render to texture (FB_W_SOF1 bit 24 at its STARTRENDER) is not shown: the core does not draw into video memory, and
	// shown it took the place of the game's picture. Demolish Fist's character select renders to a texture and then
	// its picture every other frame, the texture's render last: the board showed a black screen (2026-12-05)
	logic        sr_tex, sr_pend_tex;
	// a render to texture's target, taken with its STARTRENDER: {FB_W_SOF1 in beats, FB_W_LINESTRIDE, the last column,
	// the last row, FB_W_CTRL's pack mode, its K bit, its alpha threshold}
	wire  [60:0] sr_cfg_now = {fb_w_sof1[22:3], fb_w_stride, fb_x_max[10] ? 10'h3FF : fb_x_max[9:0], fb_y_max,
		fb_w_ctrl[2:0], fb_w_ctrl[23], fb_w_ctrl[15:8]};
	logic [60:0] sr_cfg, sr_pend_cfg, rtt_cfg;
	// ... and its background's: with a picture ahead the game has written the next STARTRENDER's registers before this
	// one's lists are finished and its background is read: {PARAM_BASE's region, the background strip's address,
	// ISP_BACKGND_T's shadow bit, skip and vertex, FPU_SHAD_SCALE's enable, ISP_BACKGND_D}
	wire  [22:0] bg_strip_now = {param_base[22:20], 20'd0} + {isp_backgnd_t[23:3], 2'd0};
	wire  [66:0] sr_bg_now = {param_base[23:20], bg_strip_now, isp_backgnd_t[27:24], isp_backgnd_t[2:0], fpu_shad_scale[8], isp_backgnd_d};
	logic [66:0] sr_bg, sr_pend_bg;
	wire  [66:0] sr_bg_v = startrender ? sr_bg_now : sr_pend_bg;     // T_IDLE: the STARTRENDER being taken
	wire         rtt_held;            // its buffer is to be drawn
	logic [1:0]  rtt_buf;             // the render to texture to draw: its buffer
	logic        rtt_new;             // one taken (T_SHOW): both its parities to draw
	logic        rtt_par;             // 240p: the texture rows the drawing goes to (odd if set)
	logic        rtt_job;             // the drawing that runs is a render to texture's
	logic [1:0]  rtt_need;            // its parities still to draw
	logic        snap_req_q;
	wire  [22:0] bg_strip = sr_bg[62:40];

	logic        bias_done;
	logic [31:0] bias_q;
	bg_bias u_bias (.clk, .go(tst == T_BG1W && m_rvalid[5]), .d(sr_bg[31:0]), .done(bias_done), .q(bias_q));
	// the copy's reads go first; the background read waits while a copy burst is out
	assign m_rd[5] = fc_reading ? fc_rd : bg_req;
	assign m_we[5] = 1'b0;
	assign m_addr[5] = fc_reading ? fc_raddr : VRAM_BASE + {6'd0, bg_a[21:2]};
	assign m_burst[5] = fc_reading ? fc_rburst : 8'd1;
	assign m_wdata[5] = '0;
	assign m_be[5] = 8'hFF;
	wire [31:0] bg_word = bg_a[22] ? m_rdata[63:32] : m_rdata[31:0];

	always_ff @(posedge clk)
	begin
		logic [1:0] f;
		logic [3:0] nk;
		nk = ahd ? li_key : ta_isp_base[23:20];
		lb_start <= 1'b0;
		lb_finish <= 1'b0;
		in_rst <= 1'b0;
		// the picture's end to the list builder when it has had the last of its words
		if (lbf_req && (ahd ? lz : tf_empty)) begin lb_finish <= 1'b1; lbf_req <= 1'b0; end
		occ <= occ + 19'(tf_w) - 19'(lb_pop);
		if (ahd && !lz && lb_pop) begin left <= left - 19'd1; lz <= left == 19'd1; end
		ev_ta <= '0;
		snap_req <= 1'b0;
		snap_flip <= 1'b0;
		if (startrender && (tst != T_IDLE || ifin || (init_wait && ahd)))
		begin
			sr_pend <= 1'b1; sr_pend_tex <= fb_w_tex; sr_pend_cfg <= sr_cfg_now; sr_pend_bg <= sr_bg_now;
			pel <= '0;
		end
		else if (!(&pel)) pel <= pel + 22'd1;
		// the picture's lists are finished (the background is read meanwhile: T_FINW)
		if (fw && lb_done) begin fw <= 1'b0; building <= 1'b0; ready[rb] <= 1'b1; end
		// Render done after its delay. Until 2026-12-10 it also waited for the picture's hand-over (T_SHOW, then
		// T_IDLE), which was no wait while the lists were all but finished at STARTRENDER; with the TA's FIFO holding a
		// whole picture they are finished up to a field and more later, and a game that waits for render done before
		// it builds its next picture stood still for that long. What it has to wait for is the change of texture
		// sets (snap_flip, at T_FIN: video memory written after render done is the next picture's) and, if that
		// change had to wait for the last picture's copy pass, for that (snap_merge): a game that rewrites a texture
		// right after render done would have it copied half written into the picture before (2026-12-04). ta_late
		// (a debug build's switch) keeps the old wait.
		rd_hold <= {1'b0, rd_hold[3:1]};
		snap_req_q <= snap_req;
		if (rd_run)
		begin
			// The clock after a pending STARTRENDER is taken: the clocks it has waited come off the delay here
			// (rd_sub: rdcnt holds the delay, pel_s the wait), as max(d - pel, 0) - 1 would have been. Nothing can
			// end the render on that clock (rd_hold was just set; tst is T_FIN), so rdcnt == 0 there is not looked
			// at. Before 2026-12-21 the compare and the subtraction were in the clock of the taking, behind the
			// buffer's key compare and the delay's choice: the system clock's worst path on seed 6 (-0.30 ns).
			if (rd_sub) rdcnt <= rd_diff[22] ? 22'd0 : rd_diff[21:0];
			else if (rdcnt == 22'd0) begin
				if (!snap_merge && (ta_late ? (!snap_req && !snap_req_q && tst == T_IDLE) : rd_hold == 4'd0))
				begin
					rd_run <= 1'b0; ev_ta[2:0] <= 3'b111;
				end
			end
			else rdcnt <= rdcnt - 22'd1;
		end
		rd_sub <= 1'b0;
		rtt_new <= 1'b0;
		if (ta_eol)
			case (ta_eol_list)
				3'd0: ev_ta[7] <= 1'b1;
				3'd1: ev_ta[8] <= 1'b1;
				3'd2: ev_ta[9] <= 1'b1;
				3'd3: ev_ta[10] <= 1'b1;
				3'd4: ev_ta[21] <= 1'b1;
				default: ;
			endcase
		// TA_LIST_INIT: a buffer neither shown nor waiting; while a STARTRENDER is being taken (the list builder
		// finishing its picture, the background read, the buffer handed over to be shown) it waits, so as not to
		// take the buffer that is about to be shown. A picture still being built is finished first and kept: Metal
		// Slug 6 builds a picture a field ahead (LIST_INIT A, its lists, LIST_INIT B, its lists, STARTRENDER A,
		// LIST_INIT A, ...), and its pictures were dropped when the next LIST_INIT threw them away. So four buffers:
		// the shown one, the one waiting to be shown, a finished one waiting for its STARTRENDER, the one being built.
		// (a picture ahead is started before the STARTRENDER that waits, which is its own)
		if (list_init) begin if (init_wait && ahd) init2 <= 1'b1; else init_wait <= 1'b1; end
		if (init2 && !init_wait) begin init2 <= 1'b0; init_wait <= 1'b1; end
		if ((list_init || init_wait) && tst == T_IDLE && !ifin && (ahd || (!startrender && !sr_pend)))
		begin
			if (building)
			begin
				lbf_req <= 1'b1;
				bufwords[bb] <= words; bufdel[bb] <= wdel;
				ifin <= 1'b1;
				init_wait <= 1'b1;
				in_pic <= 1'b0;
			end
			else
			begin
				// a buffer neither shown nor waiting to be shown; of those, one that holds no finished picture another
				// STARTRENDER may still ask for (not finished, or keyed to this region or to none) if there is one
				f = 2'd0;
				for (int b = 3; b >= 0; b--)
					if (!(have_shown && shown == 2'(b)) && !(have_pend && pend == 2'(b)) && !(rtt_held && rtt_buf == 2'(b))) f = 2'(b);
				for (int b = 3; b >= 0; b--)
					if (!(have_shown && shown == 2'(b)) && !(have_pend && pend == 2'(b)) && !(rtt_held && rtt_buf == 2'(b)) &&
					    (!ready[b] || key[b] == nk || key[b] == 4'hF)) f = 2'(b);
				bb <= f;
				// the new picture takes TA_ISP_BASE's region: an older picture there is gone (the game overwrote it)
				for (int b = 0; b < 4; b++) if (key[b] == nk) key[b] <= 4'hF;
				key[f] <= nk;
				ready[f] <= 1'b0;
				taken[f] <= 1'b0;
				building <= 1'b1;
				built_p240 <= ahd ? li_p240 : p240;
				lb_start <= 1'b1;
				init_wait <= 1'b0;
				in_pic <= 1'b1;
				if (!ahd) in_rst <= 1'b1;
				ahd <= 1'b0;
			end
		end
		// a TA_LIST_INIT that cannot start its picture yet, the one before it closed: the picture ahead
		else if (init_wait && !ahd && !in_pic && !list_init && !ta_late)
		begin
			ahd <= 1'b1; in_pic <= 1'b1; in_rst <= 1'b1;
			left <= occ - 19'(lb_pop); lz <= (occ - 19'(lb_pop)) == 19'd0;
			li_key <= ta_isp_base[23:20]; li_p240 <= p240;
		end
		if (ifin && lb_done)
		begin
			ifin <= 1'b0;
			building <= 1'b0;
			ready[bb] <= 1'b1;
		end
		// STARTRENDER
		case (tst)
			T_IDLE:
				if ((startrender || sr_pend) && !ifin && !(init_wait && ahd))
				begin
					logic [21:0] d;
					sr_pend <= 1'b0;
					sr_tex <= startrender ? fb_w_tex : sr_pend_tex;
					sr_cfg <= startrender ? sr_cfg_now : sr_pend_cfg;
					sr_bg <= sr_bg_v;
					rb_ok <= 1'b0;
					d = wdel;
					for (int b = 0; b < 4; b++)
						if (key[b] == sr_bg_v[66:63] && (ready[b] || (building && bb == 2'(b))) && !taken[b])
						begin
							rb <= 2'(b); rb_ok <= 1'b1;
							d = (building && bb == 2'(b)) ? wdel : bufdel[b];
						end
					rd_run <= 1'b1;
					rdcnt <= d;
					rd_sub <= !startrender; pel_s <= pel;
					rd_hold <= 4'hF;
					tst <= T_FIN;
				end
			T_FIN:
			begin
				snap_flip <= rb_ok;
				if (rb_ok) taken[rb] <= 1'b1;
				if (!rb_ok) tst <= T_IDLE;
				else
				begin
					// the picture still being built: its end to the list builder; the background is read meanwhile
					// (its vertices are the game's own words in video memory: read at STARTRENDER, as the chip does,
					// not a field later when the lists are finished)
					if (building && bb == rb)
					begin
						lbf_req <= 1'b1;
						bufwords[rb] <= words; bufdel[rb] <= wdel;
						in_pic <= 1'b0;
						fw <= 1'b1;
					end
					bg_a <= bg_strip;
					tst <= T_BG0;
				end
			end
			T_FINW:
				if (!fw) tst <= T_SHOW;
			// the background: ISP word, TSP word (its "use alpha"), then the colour of vertex tag_offset
			T_BG0:
				if (bg_req && !m_busy[5]) tst <= T_BG0W;
			T_BG0W:
				if (m_rvalid[5])
				begin
					logic [5:0] vs;
					logic [7:0] vo;
					logic [22:0] va;
					bg_isp <= bg_word;
					vs = 6'd3 + {3'd0, sr_bg[38:36]};
					if (sr_bg[32] && sr_bg[39]) vs = vs + {3'd0, sr_bg[38:36]};
					// vertex: x, y, z, [u, v | uv], colour
					vo = 8'(sr_bg[35:33]) * 8'(vs) + 8'd3;
					va = bg_a + {13'd0, vo, 2'd0} + 23'd12 + (bg_word[25] ? (bg_word[22] ? 23'd4 : 23'd8) : 23'd0);
					bg_va <= va;
					bg_a <= bg_a + 23'd4;
					tst <= T_BGT;
				end
			T_BGT:
				if (bg_req && !m_busy[5]) tst <= T_BGTW;
			T_BGTW:
				if (m_rvalid[5])
				begin
					bg_usea <= bg_word[20];
					bg_a <= bg_va;
					tst <= T_BG1;
				end
			T_BG1:
				if (bg_req && !m_busy[5]) tst <= T_BG1W;
			T_BG1W:
				if (m_rvalid[5])
				begin
					tst <= T_BIAS;      // (the colour into bg_am[rb])
				end
			T_BIAS:                             // the depth, as FillBGP biases it
				if (bias_done)
				begin
					// (the depth into bg_dm[rb])
					if (!rg_type2) begin presort_b[rb] <= feed_presort; tst <= T_FINW; end
					else begin bg_a <= region_base; rg_k <= 3'd0; rg_e <= 1'b1; tst <= T_RG; end
				end
			// the region array: the first entry's pre-sort bit and whether any of its five lists is there, else the second's
			T_RG:
				if (bg_req && !m_busy[5]) tst <= T_RGW;
			T_RGW:
				if (m_rvalid[5])
				begin
					if (rg_k == 3'd0) rg_p <= bg_word[29];
					else rg_e <= rg_e && bg_word[31];
					if (rg_k == 3'd6) begin presort_b[rb] <= bg_word[29]; tst <= T_FINW; end
					else if (rg_k == 3'd5 && !(rg_e && bg_word[31])) begin presort_b[rb] <= rg_p; tst <= T_FINW; end
					else begin bg_a <= (rg_k == 3'd5) ? region_base + 23'd24 : bg_a + 23'd4; rg_k <= rg_k + 3'd1; tst <= T_RG; end
				end
			T_SHOW:
				// a render to texture waits while the last one is still to be drawn or being drawn (its buffer and target are
				// in use). Until 2026-12-11 it waited only while a drawing ran: one taken before the last one's first parity
				// or between its two took its buffer and target, and the last one's rows were never all written.
				if (!(sr_tex && rtt_held))
				begin
					if (!sr_tex) begin pend <= rb; have_pend <= 1'b1; end
					else begin rtt_buf <= rb; rtt_cfg <= sr_cfg; rtt_new <= !sr_cfg[11]; end
					snap_req <= 1'b1;
					tst <= T_IDLE;
				end
			default: tst <= T_IDLE;
		endcase
		if (swap_now)
		begin
			shown <= pend; have_shown <= 1'b1; have_pend <= 1'b0;
		end
		if (rst)
		begin
			tst <= T_IDLE; building <= 1'b0; ready <= '0; taken <= '0; rd_run <= 1'b0; rd_sub <= 1'b0; init_wait <= 1'b0; have_pend <= 1'b0; lbf_req <= 1'b0;
			fw <= 1'b0; rd_hold <= '0; pel <= '0;
			in_pic <= 1'b0; ahd <= 1'b0; lz <= 1'b0; init2 <= 1'b0; occ <= '0; left <= '0; in_rst <= 1'b0;
			have_shown <= 1'b0; shown <= 2'd0; sr_pend <= 1'b0; ifin <= 1'b0;
			bb <= 2'd0;
			for (int b = 0; b < 4; b++) begin key[b] <= 4'hF; presort_b[b] <= 1'b0; end
			built_p240 <= p240;
		end
	end

	// ---------------------------------------------------------------- drawing, a field at every vertical blank
	logic        c_start, c_field, c_busy;
	logic        lm_req, lm_ack, lm_valid;
	logic [23:0] lm_addr;
	logic [7:0]  lm_len;
	logic        tx_req, tx_ack, tx_valid;
	logic [19:0] tx_addr;
	logic [8:0]  tx_beats;
	logic        fb_valid, fb_ready, fbw_idle, fbw_ready, rw_ready, rw_idle;
	logic [7:0]  fb_a;
	logic [9:0]  fb_x;
	logic [8:0]  fb_y;
	logic [23:0] fb_rgb;
	logic        rendering;
	assign snap_hold = rendering;
	// The palette a picture is drawn with is the one of the moment its STARTRENDER was written, as the chip reads it
	// while it draws, within milliseconds. Here the drawing comes a field or more later, and the games do not wait:
	// after render done they write the next frame's colours (KOF NeoWave's fighters' hit flashes and afterimages, drawn
	// with the next frame's colours), and a game that fades rewrites the palette every frame (a drawing that took a field
	// came out in bands of two palettes: Sushi Bar's first logo on the board). So the CPU writes its own copy (pal_live);
	// at STARTRENDER that is copied into pal_pend (1024 clocks), and pal_pend into the tile core's palette when the
	// picture is handed over and no drawing runs (again if a STARTRENDER rewrote pal_pend meanwhile).
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] pal_live [0:1023];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] pal_pend [0:1023];
	logic [31:0] pl_q, pp_q;
	// The fog's registers likewise (FOG_TABLE, FOG_COL_RAM, FOG_DENSITY: 130 entries), in the palette's first clocks
	(* ramstyle = "M10K, no_rw_check" *) logic [23:0] fog_live [0:255];
	(* ramstyle = "M10K, no_rw_check" *) logic [23:0] fog_pend [0:255];
	logic [23:0] fl_q, fp_q;
	logic [10:0] pc_i, pp_i;
	logic [9:0]  pc_a, pp_a;
	logic        pc_owed, pc_run, pc_v, pp_run, pp_v;
	logic [1:0]  pal_ctrl_s;            // PAL_RAM_CTRL at STARTRENDER
	// (the STARTRENDER copy writes pal_pend only: it holds back the hand-over copy, not a picture's showing or a
	// drawing. Counted as busy it held off the swap at a blank that came within its 1024 clocks: a game that sends
	// STARTRENDER late in the field never had its pictures shown, Dolphin Blue's intro frozen on the board. A hand-over
	// copy that waits past the next STARTRENDER takes that one's palette, as the copy of the moment did before.)
	assign pal_busy = pc_owed || pc_run || pc_v;
	always_ff @(posedge clk)
	begin
		if (plw_we) pal_live[plw_addr] <= plw_data;
		pp_q <= pal_live[pp_i[9:0]];
		if (pp_v) pal_pend[pp_a] <= pp_q;
		pl_q <= pal_pend[pc_i[9:0]];
		if (flw_we) fog_live[flw_addr] <= flw_data;
		fp_q <= fog_live[pp_i[7:0]];
		if (pp_v && pp_a < 10'd130) fog_pend[pp_a[7:0]] <= fp_q;
		fl_q <= fog_pend[pc_i[7:0]];
	end
	always_ff @(posedge clk)
	begin
		// STARTRENDER: the palette as it is, into pal_pend
		pp_v <= pp_run && !pp_i[10]; pp_a <= pp_i[9:0];
		if (pp_run)
		begin
			if (!pp_i[10]) pp_i <= pp_i + 11'd1;
			else if (!pp_v) pp_run <= 1'b0;
		end
		if (startrender) begin pp_run <= 1'b1; pp_i <= 11'd0; pal_ctrl_s <= pal_ctrl; end
		// a picture handed over: pal_pend into the tile core's palette
		pal_we <= pc_v; pal_waddr <= pc_a; pal_wdata <= pl_q;
		fog_we <= pc_v && pc_a < 10'd130; fog_waddr <= pc_a[7:0]; fog_wdata <= fl_q;
		pc_v <= pc_run && !pc_i[10]; pc_a <= pc_i[9:0];
		if (snap_req || (startrender && pc_run)) pc_owed <= 1'b1;
		if (pc_run)
		begin
			if (!pc_i[10]) pc_i <= pc_i + 11'd1;
			else if (!pc_v) begin pc_run <= 1'b0; pal_ctrl_r <= pal_ctrl_s; end
		end
		else if (pc_owed && !rendering && !c_start && !pp_run && !pp_v)
		begin
			pc_run <= 1'b1; pc_owed <= snap_req; pc_i <= 11'd0;
		end
		if (rst) begin pc_owed <= 1'b0; pc_run <= 1'b0; pc_v <= 1'b0; pp_run <= 1'b0; pp_v <= 1'b0; pal_ctrl_r <= '0; pal_ctrl_s <= '0; end
	end
	logic [7:0]  fields, lates;
	logic [23:0] rclk, rclk_last;
	wire  [1:0]  dbuf = rtt_job ? rtt_buf : shown;     // the buffer being drawn
	wire  [23:0] sb24 = {2'd0, dbuf, 20'd0};
	// The buffers' background colour and depth in block RAM, not in registers (2026-12-17, room: 256 registers and
	// their choice by dbuf). Written where T_BG1W and T_BIAS wrote them, read for the buffer being drawn every clock
	// with the output registered: the core has the words two clocks after dbuf changes. dbuf changes only while nothing
	// is drawn or with c_start (its swap, a render to texture's rtt_job), and the core uses them two clocks after its
	// start at the earliest (S_IDLE, S_HDR, then the early depth's clear); a buffer being drawn is taken, so none of its
	// words is written meanwhile. The reset's zeros are gone: a buffer is drawn only after its background was read.
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] bg_am [0:3];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] bg_dm [0:3];
	logic [31:0] bg_aq, bg_dq, bg_argb, bg_depth;
	always_ff @(posedge clk)
	begin
		if (tst == T_BG1W && m_rvalid[5]) bg_am[rb] <= bg_usea ? bg_word : {8'hFF, bg_word[23:0]};
		if (tst == T_BIAS && bias_done) bg_dm[rb] <= bias_q;
		bg_aq <= bg_am[dbuf]; bg_dq <= bg_dm[dbuf];
		bg_argb <= bg_aq; bg_depth <= bg_dq;
	end
	aw2d_core u_core (
		.clk, .rst, .start(c_start), .field(c_field), .hdr_base(sb24), .bg_argb(bg_argb),
		.bg_depth(bg_depth), .presort(presort_b[dbuf]), .busy(c_busy),
		.lm_req, .lm_addr, .lm_len, .lm_ack, .lm_valid, .lm_data(m_rdata),
		.pal_ctrl(pal_ctrl_r), .pal_we, .pal_waddr, .pal_wdata, .fog_we, .fog_waddr, .fog_wdata,
		.tx_req, .tx_addr, .tx_beats, .tx_ack, .tx_valid, .tx_data(m_rdata),
		.fb_valid, .fb_ready, .fb_x, .fb_y, .fb_rgb, .fb_a
	);
	assign fb_ready = rtt_job ? rw_ready : fbw_ready;
	logic [24:0] fbw_addr;
	logic        fbw_we, rw_we;
	logic [7:0]  fbw_burst;
	logic [63:0] fbw_wdata, rw_wdata;
	logic [25:0] rw_addr;
	logic [7:0]  rw_be;
	aw2d_fbw u_fbw (
		.clk, .rst, .fb_base(25'd0), .in_valid(fb_valid && !rtt_job), .in_x(fb_x),
		.in_row(built_p240 ? {fb_y[8:1], wpar} : {1'b0, fb_y}), .in_rgb(fb_rgb), .ready(fbw_ready), .idle(fbw_idle),
		.mem_we(fbw_we), .mem_addr(fbw_addr), .mem_burst(fbw_burst), .mem_wdata(fbw_wdata), .mem_busy(m_busy[1])
	);
	aw2d_rttw #(.VRAM_BASE(VRAM_BASE)) u_rttw (
		.clk, .rst, .base(rtt_cfg[60:41]), .pitch(rtt_cfg[40:32]), .xmax(rtt_cfg[31:22]), .ymax(rtt_cfg[21:12]),
		.fmt(rtt_cfg[10:9]), .kbit(rtt_cfg[8]), .athr(rtt_cfg[7:0]),
		.in_valid(fb_valid && rtt_job), .in_x(fb_x), .in_row(built_p240 ? {1'b0, fb_y[8:1], rtt_par} : {1'b0, fb_y}), .in_rgb(fb_rgb), .in_a(fb_a),
		.ready(rw_ready), .idle(rw_idle),
		.mem_we(rw_we), .mem_addr(rw_addr), .mem_burst(), .mem_wdata(rw_wdata), .mem_be(rw_be), .mem_busy(m_busy[1])
	);
	// the frame buffer, or video memory for a render to texture (one drawing at a time: the switch waits for both idle)
	assign m_we[1] = rtt_job ? rw_we : fbw_we;
	assign m_addr[1] = rtt_job ? rw_addr : FB_BASE + {1'b0, fbw_addr};
	assign m_burst[1] = rtt_job ? 8'd8 : fbw_burst;
	assign m_wdata[1] = rtt_job ? rw_wdata : fbw_wdata;
	assign m_rd[1] = 1'b0;
	assign m_be[1] = rtt_job ? rw_be : 8'hFF;
	// textures: a codebook (256 beats) as four bursts
	logic [1:0] tx_sub;
	assign m_rd[2] = tx_req;
	assign m_we[2] = 1'b0;
	assign m_addr[2] = TEX_BASE + {6'd0, tx_addr} + {18'd0, tx_sub, 6'd0};
	assign m_burst[2] = tx_beats[8] ? 8'd64 : 8'd4;
	assign m_wdata[2] = '0;
	assign m_be[2] = 8'hFF;
	assign tx_ack = tx_req && !m_busy[2] && (!tx_beats[8] || tx_sub == 2'd3);
	assign tx_valid = m_rvalid[2];
	always_ff @(posedge clk)
		if (rst) tx_sub <= 2'd0;
		else if (tx_req && !m_busy[2] && tx_beats[8]) tx_sub <= tx_sub + 2'd1;
	// lists: the tile core reads
	assign m_rd[4] = lm_req;
	assign m_we[4] = 1'b0;
	assign m_addr[4] = LIST_BASE + {2'd0, lm_addr};
	assign m_burst[4] = lm_len;
	assign m_wdata[4] = '0;
	assign m_be[4] = 8'hFF;
	assign lm_ack = lm_req && !m_busy[4];
	assign lm_valid = m_rvalid[4];

	// A picture is drawn once, as the chip renders it once, then the frame buffer holds it (drawn on every field, a
	// picture the game leaves up while it loads the next scene's textures came out with those textures). 480i: the
	// rows of both parities, the coming field's first at the vertical blank; the other parity's follow as soon as
	// those are done if no new picture waits and they fit in the field (half_long), else at a later blank. Which
	// parities are still missing is kept: when a field's drawing ran past a blank, the next start used to be two fields
	// on, the same parity again, and the other parity's rows kept an old picture for as long as that went on (Metal
	// Slug 6's demo on the board). 240p: two draws at two blanks (the rows written are shown from the draw after).
	// At a blank with both parities to draw, the one whose rows hold the older picture goes first, the coming field's
	// when they hold the same: a draw longer than a field with a new picture waiting at every blank drew the coming
	// field's parity every time, and the other parity's rows kept a picture seconds old (Dolphin Blue's demo on the
	// board: about 1.5 fields a parity, a new picture each time).
	logic [1:0] need;                   // 480i: parities still to draw; 240p: draws still to make (one a bit)
	logic       copy_d;
	logic [7:0] pic;                    // the shown picture's number (one on at each swap)
	logic [7:0] dpic [0:1];             // 480i: the picture a parity's rows were last drawn from
	// A blank that finds the textures' copy (vram_snap) or the palette's still running: the swap and the drawing wait for
	// its end, as long as the vertical blank lasts (vb_open: 20 lines, 103,000 clocks; a pass takes 8,300 and about 130 more a
	// block). Until 2026-12-30 they waited for the next blank: a game that hands a picture over every field, each time in
	// the last 5% of it, never had one shown (Dolphin Blue's submarine on the board: the same picture for up to 23 fields,
	// one parity of it drawn, a hand-over in every field).
	wire        blk = snap_busy || pal_busy || snap_req;   // (snap_req: the copy asked for is busy from the next clock on)
	logic       vb_late;
	wire        vgo = vbl_start || (vb_late && vb_open);
	always_ff @(posedge clk)
	begin
		if (vbl_start) vb_late <= !rendering && blk && !copy_mode && (have_pend || (have_shown && need != 2'b00));
		else if (go_v || rendering || !vb_open) vb_late <= 1'b0;
		if (rst) vb_late <= 1'b0;
	end
	wire  swap_now = vgo && !rendering && have_pend && tst != T_SHOW && !blk;   // the waiting picture becomes the shown one
	wire  [1:0] need_v = swap_now ? 2'b11 : (have_shown ? need : 2'b00);
	wire  [7:0] pic_v = swap_now ? pic + 8'd1 : pic;
	wire        cpar = fld ^ swap ^ flip;   // the coming field's parity (flipped: the other rows)
	wire  [7:0] age_c = pic_v - dpic[cpar];
	wire  [7:0] age_o = pic_v - dpic[!cpar];
	wire  par_v = (need_v[!cpar] && (!need_v[cpar] || age_o > age_c)) ? !cpar : cpar;
	wire  go_v = vgo && !rendering && need_v != 2'b00 && !copy_mode && !blk;
	// a render to texture's parity: between blanks, before a parity left over
	wire  go_r = !vgo && !rendering && !c_start && rtt_need != 2'b00 && !snap_busy && !pal_busy;
	// The parity left over is drawn between blanks only if it ends before the next one: a drawing that runs over a
	// blank holds back the swap, so a picture ready by then waited a whole field more (Hokuto no Ken's cut scenes on
	// the board, 2026-12-22: 55 to 85% of a field a parity, every second one ran over). A first parity starts at a
	// blank and the second takes about as long, so it fits if the first took under half a field (655,360 clocks of
	// 1,351,350). Else the next blank chooses: the new picture if there is one, or this parity. After a drawing of
	// about a field or more (1,310,720) it starts at once as before: that one ran over the blank already, and waiting
	// for another left most pictures with one parity (tb_pvr -loop2, Dolphin Blue's heaviest scene with a slow memory).
	logic       half_long;
	wire  go_m = !vgo && !rendering && !c_start && !built_p240 && have_shown && !have_pend && need != 2'b00
		&& !half_long && !copy_mode && !snap_busy && !pal_busy && !go_r;                    // between blanks: the parity left over
	assign rtt_held = rtt_need != 2'b00 || rtt_job || rtt_new;
	logic [3:0] rtts;                   // render to texture parities drawn (debug)
	always_ff @(posedge clk)
	begin
		c_start <= 1'b0;
		if (rendering)
		begin
			rclk <= rclk + 24'd1;
			if (!c_busy && !c_start && fbw_idle && rw_idle)
			begin
				rendering <= 1'b0; rtt_job <= 1'b0;
				if (!rtt_job) begin rclk_last <= rclk; half_long <= rclk[23:17] >= 7'd5 && rclk[23:17] < 7'd10; end
			end
		end
		if (vbl_start && rendering) lates <= lates + 8'd1;   // (wraps: Atomiswave.sv's speed monitor counts its steps)
		if (swap_now) begin need <= 2'b11; pic <= pic + 8'd1; end
		if (go_v || go_m)
		begin
			if (built_p240)
			begin
				dpar <= wpar; wpar <= !wpar;
				c_field <= 1'b0;
				need <= need_v[1] ? {1'b0, need_v[0]} : 2'b00;
			end
			else if (go_v) begin c_field <= par_v; need <= need_v & ~(2'b01 << par_v); dpic[par_v] <= pic_v; end
			else begin c_field <= need[1]; need <= need[1] ? {1'b0, need[0]} : 2'b00; dpic[need[1]] <= pic; end
			c_start <= 1'b1;
			rendering <= 1'b1;
			rclk <= 24'd0;
			fields <= fields + 8'd1;
		end
		if (go_r)
		begin
			// 240p: the lists hold the even rows only, each sampled between its two lines (aw2d_lb.sv): they are drawn
			// twice, into the texture's even rows and then its odd ones. Until 2026-12-13 a render to texture was not
			// drawn at all in 240p and the game showed what the texture's memory held (Dolphin Blue's continue screen:
			// red noise behind the text, on the owner's MiSTercade)
			c_field <= !built_p240 && !rtt_need[0];
			rtt_par <= !rtt_need[0];
			rtt_need <= rtt_need[0] ? {rtt_need[1], 1'b0} : 2'b00;
			c_start <= 1'b1;
			rendering <= 1'b1;
			rtt_job <= 1'b1;
			rclk <= 24'd0;
			rtts <= rtts + 4'd1;
		end
		if (rtt_new) rtt_need <= 2'b11;
		copy_d <= copy_mode;
		if (copy_d && !copy_mode) need <= 2'b11;    // the copy wrote over the frame buffer
		if (rst)
		begin
			rendering <= 1'b0; fields <= '0; lates <= '0; wpar <= 1'b1; dpar <= 1'b0; need <= 2'b00;
			pic <= 8'd0; dpic[0] <= 8'd0; dpic[1] <= 8'd0;
			rtt_job <= 1'b0; rtt_need <= 2'b00; rtts <= 4'd0; half_long <= 1'b0;
		end
	end

	// ---------------------------------------------------------------- the CPU's own frame buffer, copied
	logic [3:0]  idle_f;                // fields since the last STARTRENDER (saturating)
	always_ff @(posedge clk)
	begin
		if (startrender) idle_f <= 4'd0;
		else if (vbl_start && idle_f != 4'hF) idle_f <= idle_f + 4'd1;
		if (rst) idle_f <= 4'hF;
	end
	// the frame buffers the last two STARTRENDERs drew into (FB_W_SOF1): the chip's pictures land in video memory and
	// the display shows them from there, this core's only in its own frame buffer. While the display points at one of
	// them (a game loading for seconds after its last picture) the picture is drawn on; the copy is for frame buffers
	// the CPU fills itself (the BIOS's)
	logic [22:0] rsof_a, rsof_b;
	logic [1:0]  rsof_n;
	always_ff @(posedge clk)
	begin
		if (startrender && !fb_w_tex) begin rsof_b <= rsof_a; rsof_a <= fb_w_sof1; rsof_n <= {rsof_n[0], 1'b1}; end
		if (rst) rsof_n <= 2'd0;
	end
	wire shows_render = (rsof_n[0] && fb_r_sof1[22:0] == rsof_a) || (rsof_n[1] && fb_r_sof1[22:0] == rsof_b);
	assign copy_mode = (idle_f >= 4'd4) && fb_r_ctrl[0] && !shows_render;

	typedef enum logic [2:0] { F_IDLE, F_LINE, F_RD, F_RDW, F_WR } fst_t;
	fst_t fs;
	logic [8:0]  frow;                  // the output row (0..479)
	logic [22:0] fsrc;                  // the line's next longword, video memory over the 32-bit path
	logic [9:0]  fleft;                 // longwords of the line still to read
	logic [9:0]  fpx;                   // pixels into the line buffer
	logic [6:0]  fn;                    // beats of the read burst still to come
	logic [8:0]  fwb;                   // beats of the row written (two pixels a beat)
	logic [23:0] feven;                 // 0888: the even pixel, waiting for its partner



	(* ramstyle = "M10K, no_rw_check" *) logic [47:0] flb [0:319];   // pixel pairs
	logic [47:0] flq;
	wire  [1:0]  fdepth = fb_r_ctrl[3:2];
	wire  [9:0]  fxw = fb_r_size[9:0] + 10'd1;                     // longwords a line
	wire  [9:0]  fstride = fb_r_size[9:0] + fb_r_size[29:20];      // longwords from a line's start to the next's
	wire         fwtake = (fs == F_WR) && !m_busy[6] && !tf_active;
	assign fc_wr = fs == F_WR;
	wire  [8:0]  fwb_n = fwb + 9'(fwtake);
	assign fc_reading = (fs == F_RD || fs == F_RDW);
	assign bg_out = (tst == T_BG0W || tst == T_BG1W || tst == T_RGW);
	assign bg_req = (tst == T_BG0 || tst == T_BGT || tst == T_BG1 || tst == T_RG) && !fc_reading;
	assign fc_rd = (fs == F_RD) && !bg_out;
	assign fc_raddr = VRAM_BASE + {6'd0, fsrc[21:2]};
	assign fc_rburst = {1'b0, fn};
	// (the master is the tile accelerator FIFO's too: tf_active)
	assign m_rd[6] = tf_mrd;
	assign m_we[6] = tf_active ? tf_mwe : (fs == F_WR);
	assign m_addr[6] = tf_active ? tf_maddr : FB_BASE + {8'd0, frow, 9'd0} + {17'd0, fwb[8:6], 6'd0};
	assign m_burst[6] = tf_active ? tf_mburst : 8'd64;
	assign m_wdata[6] = tf_active ? tf_mwdata : {8'd0, flq[47:24], 8'd0, flq[23:0]};
	assign m_be[6] = 8'hFF;
	function automatic logic [23:0] px16(input logic [15:0] p, input logic rgb565);
		logic [7:0] r, g, b;
		if (rgb565) begin r = {p[15:11], p[15:13]}; g = {p[10:5], p[10:9]}; b = {p[4:0], p[4:2]}; end
		else begin r = {p[14:10], p[14:12]}; g = {p[9:5], p[9:7]}; b = {p[4:0], p[4:2]}; end
		return {r, g, b};
	endfunction
	always_ff @(posedge clk)
	begin
		flq <= flb[(fs == F_WR) ? fwb_n : 9'd0];
		case (fs)
			F_IDLE:
				if (vbl_start && copy_mode && !rendering) begin frow <= 9'd0; fs <= F_LINE; end
			F_LINE:
			begin
				logic [8:0]  line;
				logic [22:0] base;
				logic [19:0] off;
				// interlaced: the fields' lines from SOF1 and SOF2 in turn; progressive with more than 256 lines (the
				// Atomiswave's own 31 kHz mode, 480 lines): line for line; otherwise (240 lines) each line twice
				line = (!spg_control[4] && |fb_r_size[19:18]) ? frow : {1'b0, frow[8:1]};
				base = (spg_control[4] && frow[0]) ? fb_r_sof2[22:0] : fb_r_sof1[22:0];
				off = 20'(line) * 20'(fstride);
				fsrc <= base + {1'b0, off, 2'd0};
				fleft <= fxw;
				fn <= (fxw > 10'd64) ? 7'd64 : fxw[6:0];
				fpx <= 10'd0;
				fwb <= 9'd0;
				fs <= F_RD;
			end
			F_RD:
				if (fc_rd && !m_busy[5]) fs <= F_RDW;
			F_RDW:
				if (m_rvalid[5])
				begin
					logic [31:0] w;
					w = fsrc[22] ? m_rdata[63:32] : m_rdata[31:0];
					if (fdepth == 2'd3)
					begin
						if (!fpx[0]) feven <= w[23:0];
						else if (fpx < 10'd640) flb[fpx[9:1]] <= {w[23:0], feven};
						fpx <= fpx + 10'd1;
					end
					else
					begin
						if (fpx < 10'd640) flb[fpx[9:1]] <= {px16(w[31:16], fdepth[0]), px16(w[15:0], fdepth[0])};
						fpx <= fpx + 10'd2;
					end
					fsrc <= fsrc + 23'd4;
					fleft <= fleft - 10'd1;
					fn <= fn - 7'd1;
					if (fn == 7'd1)
					begin
						if (fleft == 10'd1) fs <= F_WR;
						else
						begin
							fn <= (fleft - 10'd1 > 10'd64) ? 7'd64 : 7'(fleft - 10'd1);
							fs <= F_RD;
						end
					end
				end
			F_WR:
				if (fwtake)
				begin
					fwb <= fwb + 9'd1;
					if (fwb == 9'd319)
					begin
						frow <= frow + 9'd1;
						fs <= (frow == 9'd479) ? F_IDLE : F_LINE;
					end
				end
			default: fs <= F_IDLE;
		endcase
		if (rst) fs <= F_IDLE;
	end

	assign dbg_ta = {lb_start, lb_eol, lb_eol_list, take && !sel_c2, take && sel_c2, sink, ti_data};
	assign dbg = {fields, lates, rclk_last, words[23:0], lb_dropped, 2'd0, shown, 2'd0, pend, ready, have_shown,
		have_pend, building, rendering, tst, rtts, scanline, fieldnum, vflag, sc_late, 1'b0, !tf_empty, c_field, pic};   // (bit 9: words of a picture not yet through the list builder)
endmodule
`default_nettype wire
