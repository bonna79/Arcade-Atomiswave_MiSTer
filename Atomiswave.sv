//============================================================================
//
//  Atomiswave for MiSTer -- work in progress: the 2D core (a test build).
//
//  The whole machine (rtl/aw_sys.sv): the SH-4 (HS3-derived, rtl/sh4/) on its own clock, Holly's system block and DMA
//  engines, the cartridge board, the PowerVR2 as a lean 2D renderer, the AICA (its ARM and voices, no DSP yet), every
//  memory in DDR3. A game is loaded by its .mra (tools/aw_rom/mkmra.py) from your own MAME ROM zips straight into DDR3
//  at 0x24000000 (header, BIOS, cartridge). Video at 480i or 240p for a 15 kHz CRT, or 480p (31 kHz, CEA-861's
//  720 x 480p) for an HDMI monitor or a VGA display.
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////
assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
`ifdef AW_MAIN_SDRAM
// main RAM in the SDRAM module (rtl/sdram_main.sv, the machine's clock): the chip's clock is that clock inverted, its
// byte masks follow A12:A11 (the MiSTer boards' convention)
wire [12:0] sd_a;
wire [1:0]  sd_ba;
wire [3:0]  sd_cmd;
wire [15:0] sd_dq_o;
wire        sd_dq_oe;
assign SDRAM_DQ = sd_dq_oe ? sd_dq_o : 16'hZZZZ;
assign SDRAM_A = sd_a;
assign SDRAM_BA = sd_ba;
assign {SDRAM_nCS, SDRAM_nRAS, SDRAM_nCAS, SDRAM_nWE} = sd_cmd;
assign SDRAM_CKE = 1'b1;
assign {SDRAM_DQMH, SDRAM_DQML} = sd_a[12:11];
altddio_out #(.extend_oe_disable("OFF"), .intended_device_family("Cyclone V"), .invert_output("OFF"), .lpm_hint("UNUSED"),
	.lpm_type("altddio_out"), .oe_reg("UNREGISTERED"), .power_up_high("OFF"), .width(1)) u_sdclk (
	.datain_h(1'b0), .datain_l(1'b1), .outclock(clk_sys), .dataout(SDRAM_CLK),
	.aclr(1'b0), .aset(1'b0), .oe(1'b1), .outclocken(1'b1), .sclr(1'b0), .sset(1'b0));
`else
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;
`endif
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign AUDIO_S   = 1;
assign AUDIO_MIX = 0;
assign LED_DISK  = 0;
assign LED_POWER = 0;
assign BUTTONS   = 0;

//////////////////////////////////////////////////////////////////

wire [127:0] status;
wire   [1:0] buttons;
wire         forced_scandoubler;
wire         direct_video;
wire  [21:0] gamma_bus;
wire  [1:0] ar = status[122:121];
reg   [2:0] scale_sel;
always @* case (status[34:32])
	3'd1:    scale_sel = 3'd1;
	3'd2:    scale_sel = 3'd4;
	3'd3:    scale_sel = 3'd2;
	3'd4:    scale_sel = 3'd3;
	default: scale_sel = 3'd0;
endcase
wire        fs_int = (ar == 2'd1) && (scale_sel != 3'd0) && (HDMI_WIDTH != 12'd0) && (HDMI_HEIGHT != 12'd0);

`include "build_id.v"
// No file line: the games come from .mra files only. Service menu (T12) holds the Test button (the board's test menu).
// The DV1 / CRT build (MISTER_DEBUG_NOHDMI: no HDMI scaler) leaves out what only the scaler uses: the HDMI deinterlace,
// Aspect ratio and Scale lines and video_freak, and the scandoubler (31 kHz VGA). The HDMI build keeps them.
// The CRT build (2026-12-13): 480i at 15 kHz on the VGA connector only. The 480p choice (status bit 13) is gone and
// the HDMI port carries no picture (MISTER_VGA_ONLY, sys_top.v); a separate HDMI build is to give native 480p.
localparam [0:0] V480P = 1'b0;

localparam CONF_STR = {
	"Atomiswave;;",
	"O[3],480i fields,Normal,Swapped;",
	"O[6],480i flicker filter,On,Off;",
`ifndef MISTER_DEBUG_NOHDMI
	"O[4],HDMI deinterlace,Weave,Bob;",
`endif
	"P1,CPU clock (overclock);",
	"P1O[9:8],Clock,73.6 MHz: No OC (Safe),90 MHz: Min OC,101 MHz: Avg OC,115.7 MHz: Max OC;",
	"P1R0,Reset to apply;",
	"P1-;",
	"P1-,Above 73.6 MHz the CPU runs;",
	"P1-,faster than the FPGA design;",
	"P1-,is verified for. Games may;",
	"P1-,then hang or restart or show;",
	"P1-,glitches: if one does lower;",
	"P1-,the clock for that game.;",
	"P1-,Overclocking is generally;",
	"P1-,safe to try: only the clock;",
	"P1-,is raised (no voltage) so it;",
	"P1-,should not harm the MiSTer.;",
	"P1-,Use it at your own risk.;",
	"-;",
	"O[10],Autosave NVRAM,On,Off;",
	"T[11],Save NVRAM;",
	"T[12],Service menu;",
	"O[14],Speed monitor,Off,On;",
	"-;",
`ifndef MISTER_DEBUG_NOHDMI
	"O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"O[34:32],Scale,Normal,V-Integer,HV-Integer,Narrower HV-Integer,HV-Integer+;",
	"-;",
`endif
	"I,Slow: the CPU (game),Slow: the renderer;",
	"R0,Reset;",
	"J1,A,B,C,D,E,Start,Coin,Test,Service;",
	"jn,A,B,X,Y,R,Start,Select,L,R2;",
	"V,v",`BUILD_DATE
};

////////////////////   CLOCKS   ///////////////////

wire clk_sys;           // 81 MHz: the machine (pixels 81 / 6 = 13.5 MHz)
wire clk_vid;           // 27 MHz: the video out (CLK_VIDEO), a third of clk_sys from the same PLL (edges aligned)
wire clk_cpu;           // the SH-4: 73.6, 90, 101.25 or 115.7 MHz by the OSD (cpu_clk.sv), set while the machine is held
wire pll_locked;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_vid),
	.locked(pll_locked)
);

wire       cpu_clk_busy;
wire [7:0] cpu_pclk;    // the timers' tick: cpu_pclk / 81 of the CPU's clocks
reg        hold = 1'b1;
cpu_clk u_cpuclk (.clk_50(CLK_50M), .sel(status[9:8]), .hold(hold), .clk_cpu(clk_cpu), .busy(cpu_clk_busy),
	.pclk_num(cpu_pclk));

///////////////////////////////////////////////////

wire         ioctl_download;
wire         ioctl_wr;
wire  [15:0] ioctl_index;
wire  [26:0] ioctl_addr;
wire   [7:0] ioctl_dout;
wire  [31:0] joystick_0, joystick_1, joystick_2, joystick_3;

wire         ioctl_upload;
wire   [7:0] nv_rdata;
wire         nv_stall;
reg          nv_req = 1'b0;
localparam [7:0] NV_INDEX = 8'd4;     // the backup SRAM: the MRA's <nvram index="4" size="131072"/>
reg        pm_info_req = 1'b0;   // the speed monitor's message (SPEED MONITOR, below)
reg  [7:0] pm_info = 8'd1;
hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),

	.buttons(buttons),
	.status(status),
	// 0: direct video (the CRT build has no 480p choice, 2026-12-13)
	.status_menumask({15'd0, direct_video}),
	.info_req(pm_info_req),
	.info(pm_info),
	.forced_scandoubler(forced_scandoubler),
	.direct_video(direct_video),
	.gamma_bus(gamma_bus),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1),
	.joystick_2(joystick_2),
	.joystick_3(joystick_3),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_upload(ioctl_upload),
	.ioctl_upload_req(nv_req),
	.ioctl_upload_index(NV_INDEX),
	.ioctl_din(nv_rdata),
	.ioctl_rd(),
	.ioctl_wait(nv_stall)
);

///////////////////////   LOAD   ///////////////////////

// The game goes straight into DDR3 at 0x24000000 from the MAME zips by an .mra (tools/aw_rom/mkmra.py): the BIOS and
// the cartridge's pieces as index 2, each written by Main_MiSTer at its own address, the saved backup SRAM as index 4
// (through the core: aw_nvram.sv), then the header as index 1, last. The machine is held from the first download on and
// starts when an index-1 download ends, then reads the header itself. (A single .aw image file through the OSD was the
// other way in, taken out 2026-11-29.)
wire        game_dl = ioctl_download && (ioctl_index[5:0] == 6'd1);
wire        part_dl = ioctl_download && (ioctl_index[5:0] == 6'd2);
reg         game_dl_d = 1'b0;
reg         loaded = 1'b0;
always @(posedge clk_sys)
begin
	game_dl_d <= game_dl;
	if (part_dl || (game_dl && !game_dl_d)) loaded <= 1'b0;
	if (game_dl_d && !game_dl) loaded <= 1'b1;
end

// The backup SRAM to and from the SD card (as the owner's PGM2 and Atari GX2 cores): a game's load clears it first (the
// last game's must not stay), Main_MiSTer then sends the saved file if there is one (index 4); the core asks it to
// read the SRAM back (ioctl_upload_req) when the OSD opens after the game wrote it (Autosave NVRAM On, the default) and
// on Save NVRAM. The games write it often (the BIOS some 45 times a field), so with Autosave a save comes with every
// opening of the OSD while a game runs.
wire        nv_dl = ioctl_download && (ioctl_index[7:0] == NV_INDEX);
wire        nv_ul = ioctl_upload && (ioctl_index[7:0] == NV_INDEX);
wire        sram_wr;
reg         part_dl_d = 1'b0, nv_cleared = 1'b0, nv_clr = 1'b0;
reg         nv_dirty = 1'b0, nv_ul_d = 1'b0, osd_d = 1'b0, save_d = 1'b0;
always @(posedge clk_sys)
begin
	part_dl_d <= part_dl;
	nv_clr <= part_dl && !part_dl_d && !nv_cleared;
	if (nv_clr) nv_cleared <= 1'b1;
	if (game_dl_d && !game_dl) nv_cleared <= 1'b0;
	nv_ul_d <= nv_ul;
	osd_d   <= OSD_STATUS;
	save_d  <= status[11];
	nv_req  <= (nv_dirty & !status[10] & OSD_STATUS & !osd_d) | (status[11] & !save_d);
	if (sram_wr) nv_dirty <= 1'b1;
	else if (game_dl || part_dl || nv_dl || (nv_ul && !nv_ul_d)) nv_dirty <= 1'b0;
end

wire        reset_sw = RESET | status[0] | buttons[1];
// the machine is held at least 4,096 clocks after its last reason (time for cpu_clk.sv to see it) and while the CPU's
// clock is being set; a new clock is set only then, so it never changes under a running CPU
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *) reg [1:0] ccb_s;
reg  [11:0] hold_n;
wire        hold_why = reset_sw | game_dl | part_dl | nv_dl | !loaded | !pll_locked;
always @(posedge clk_sys)
begin
	ccb_s <= {ccb_s[0], cpu_clk_busy};
	hold_n <= hold_why ? 12'hFFF : (hold_n != 12'd0) ? hold_n - 12'd1 : 12'd0;
	hold <= hold_why | (hold_n != 12'd0) | ccb_s[1];
end

///////////////////////   INPUT   ///////////////////////

// MiSTer joystick bits: 0 right, 1 left, 2 down, 3 up, then J1's buttons: 4 A, 5 B, 6 C, 7 D, 8 E, 9 Start, 10 Coin,
// 11 Test, 12 Service. The Atomiswave controller's key bits (holly_maple.sv): 0 BTN2, 1 BTN1, 2 BTN0, 3 START, 4 UP,
// 5 DOWN, 6 LEFT, 7 RIGHT, 9 BTN4, 10 BTN3, 13 SERVICE, 14 TEST.
function automatic [15:0] awpad(input [31:0] j);
	awpad = {1'b0, j[11], j[12], 2'b00, j[7], j[8], 1'b0, j[0], j[1], j[2], j[3], j[9], j[4], j[5], j[6]};
endfunction
wire [15:0] pad [0:3];
// the OSD's Service menu: Test held a quarter of a second, as if pressed on the board (its test menu)
reg  [24:0] svc_n = 25'd0;
reg         svc_d = 1'b0;
always @(posedge clk_sys)
begin
	svc_d <= status[12];
	if (status[12] && !svc_d) svc_n <= 25'd20_000_000;
	else if (svc_n != 25'd0) svc_n <= svc_n - 25'd1;
end
assign pad[0] = awpad(joystick_0) | ((svc_n != 25'd0) ? 16'h4000 : 16'h0000);
assign pad[1] = awpad(joystick_1);
assign pad[2] = awpad(joystick_2);
assign pad[3] = awpad(joystick_3);
wire  [3:0] coin = {joystick_3[10], joystick_2[10], joystick_1[10], joystick_0[10]};

///////////////////////   THE MACHINE   ///////////////////////

wire        ce_pix, hblank, vblank, hsync, vsync, field;
wire [23:0] rgb;
wire [255:0] dbg;
wire [191:0] dbg2;
wire [31:0] dbg3;
wire        hdr_ok;
wire signed [15:0] audio_l, audio_r;
// the timers' 50 MHz against the CPU's clock: 5 x divider / 81 of it (cpu_clk.sv)
aw_sys #(.PCLK_NUM(55), .PCLK_DEN(81), .PCLK_RT(1), .CLK_HZ(81_000_000)) u_sys
(
	.clk_cpu(clk_cpu), .clk(clk_sys), .rst_mem(~pll_locked), .rst(hold), .hdr_ok(hdr_ok), .pclk_num(cpu_pclk),
	.pad(pad), .pad_present(4'b0011), .coin(coin),
	// 15 kHz is 480i only (the 240p choice is gone: status bit 2 is ignored); 480p draws as 240p and doubles the lines
	.p240(V480P), .p480(V480P), .swap(status[3]), .filt(~status[6]), .spg_fast(1'b0), .l2_dis(1'b0),
	.ce_pix, .hblank, .vblank, .hsync, .vsync, .field, .rgb,
	.audio_l, .audio_r,
	.ld_we(1'b0), .ld_addr(26'd0), .ld_data(64'd0), .ld_be(8'd0), .ld_busy(),
	.nv_clr, .nv_dl, .nv_wr(ioctl_wr), .nv_ul, .nv_addr(ioctl_addr[16:0]), .nv_wdata(ioctl_dout), .nv_rdata, .nv_stall,
	.sram_wr,
	.ddr_busy(DDRAM_BUSY), .ddr_burst(DDRAM_BURSTCNT), .ddr_addr(DDRAM_ADDR), .ddr_dout(DDRAM_DOUT),
	.ddr_dout_ready(DDRAM_DOUT_READY), .ddr_rd(DDRAM_RD), .ddr_din(DDRAM_DIN), .ddr_be(DDRAM_BE), .ddr_we(DDRAM_WE),
`ifdef AW_MAIN_SDRAM
	.sd_a, .sd_ba, .sd_cmd, .sd_dq_o, .sd_dq_oe, .sd_dq_i(SDRAM_DQ),
`endif
	.dbg, .dbg2, .dbg3, .dbg_reg(), .dbg_reg_we(), .dbg_reg_addr(), .dbg_reg_wdata(), .dbg_ta()
);
assign DDRAM_CLK = clk_sys;

assign AUDIO_L = audio_l;
assign AUDIO_R = audio_r;

///////////////////////   VIDEO   ///////////////////////

// (status bits 5 and 7 were the diagnostic overlay and the second-level cache's switch, taken out 2026-11-29 for the
// room they took: the debug builds' register log, AW_DBGLOG, shows what the overlay did)
wire [23:0] ovl_rgb = hold ? 24'd0 : rgb;

// The scan-out runs on clk_sys and changes its outputs on a pixel tick (ce_pix the clock after): every 6 clocks at
// 15 kHz (13.5 MHz), every 3 in 480p (27 MHz). They are taken into the 27 MHz video clock, so that HDMI's clock (the
// framework's direct video: HDMI_TX_CLK is CLK_VIDEO) is the true pixel clock in 480p: a pixel each video clock in
// 480p, every other one at 15 kHz. clk_vid is clk_sys / 3 from the same PLL: the paths are timed as related clocks
// (12.3 ns at worst), no synchronizers. v81 and its toggle change on the same edge; the toggle seen changed in the
// video clock marks a new pixel there (ce_vid, with it in v_q).
reg  [28:0] v81;
reg         t81 = 1'b0;
always @(posedge clk_sys)
	if (ce_pix)
	begin
		v81 <= {ovl_rgb, hsync, vsync, hblank, vblank, field};
		t81 <= !t81;
	end
reg  [28:0] v_s, v_q;
reg         t_s, t_d, ce_vid;
reg         dv_de_core;
always @(posedge clk_vid)
begin
	v_s <= v81;
	t_s <= t81;
	t_d <= t_s;
	v_q <= v_s;
	ce_vid <= t_s ^ t_d;
	dv_de_core <= V480P;
end
wire [23:0] vid_rgb = v_q[28:5];
wire        vid_hs = v_q[4], vid_vs = v_q[3], vid_hb = v_q[2], vid_vb = v_q[1], vid_f1 = v_q[0];

wire        vga_de_mix;
assign CLK_VIDEO = clk_vid;
assign VGA_F1 = vid_f1;
// direct video's HDMI DE from the core's blanking in 480p (CEA-861's 720 x 480), else made from the syncs (sys_top.v)
assign HDMI_DV_DE = dv_de_core;
assign VGA_SL = 2'd0;
assign HDMI_BOB_DEINT = status[4];
video_mixer #(.LINE_LENGTH(640), .HALF_DEPTH(0), .GAMMA(1)) video_mixer
(
	.CLK_VIDEO(clk_vid),
	.CE_PIXEL(CE_PIXEL),
	.ce_pix(ce_vid),
`ifdef MISTER_DEBUG_NOHDMI
	.scandoubler(1'b0),
`else
	.scandoubler(forced_scandoubler),
`endif
	.hq2x(1'b0),
	.gamma_bus(gamma_bus),
	.R(vid_rgb[23:16]),
	.G(vid_rgb[15:8]),
	.B(vid_rgb[7:0]),
	.HSync(vid_hs),
	.VSync(vid_vs),
	.HBlank(vid_hb),
	.VBlank(vid_vb),
	.HDMI_FREEZE(1'b0),
	.freeze_sync(),
	.VGA_R(VGA_R),
	.VGA_G(VGA_G),
	.VGA_B(VGA_B),
	.VGA_VS(VGA_VS),
	.VGA_HS(VGA_HS),
	.VGA_DE(vga_de_mix)
);

`ifdef MISTER_DEBUG_NOHDMI
assign VGA_DE    = vga_de_mix;
assign VIDEO_ARX = 13'd4;
assign VIDEO_ARY = 13'd3;
`else
video_freak video_freak
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.VGA_VS(VGA_VS),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(VGA_DE),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),
	.VGA_DE_IN(vga_de_mix),
	.ARX(fs_int ? HDMI_WIDTH  : (ar == 2'd0) ? 12'd4 : {10'd0, ar - 2'd1}),
	.ARY(fs_int ? HDMI_HEIGHT : (ar == 2'd0) ? 12'd3 : 12'd0),
	.CROP_SIZE(12'd0),
	.CROP_OFF(5'd0),
	.SCALE(scale_sel)
);
`endif

///////////////////////   SPEED MONITOR   ///////////////////////

// The OSD's Speed monitor: once a second (60 fields), when fewer than 57 new pictures were shown and some were, a
// message says which side was late: the renderer if its drawings ran past a vertical blank more than twice, else the
// CPU (the game did not hand pictures over in time; a game's own 30 fps stretches show as that too). From holly_pvr's
// debug word: pic (the shown picture's number, +1 at each swap) and lates (+1 at each blank a drawing runs into).
reg  [7:0] pm_pic_d = 8'd0, pm_late_d = 8'd0;
reg        pm_vb_d = 1'b0;
reg  [5:0] pm_fields = 6'd0;
reg  [6:0] pm_pics = 7'd0, pm_lates = 7'd0;
always @(posedge clk_sys)
begin
	pm_pic_d  <= dbg[7:0];
	pm_late_d <= dbg[119:112];
	pm_vb_d   <= vblank;
	pm_info_req <= 1'b0;
	if (vblank && !pm_vb_d)
	begin
		if (pm_fields == 6'd59)
		begin
			pm_fields <= 6'd0; pm_pics <= 7'd0; pm_lates <= 7'd0;
			if (status[14] && !hold && pm_pics != 7'd0 && pm_pics < 7'd57)
			begin
				pm_info <= (pm_lates > 7'd2) ? 8'd2 : 8'd1;
				pm_info_req <= 1'b1;
			end
		end
		else pm_fields <= pm_fields + 6'd1;
	end
	else
	begin
		if (dbg[7:0] != pm_pic_d && pm_pics != 7'd127) pm_pics <= pm_pics + 7'd1;
		if (dbg[119:112] != pm_late_d && pm_lates != 7'd127) pm_lates <= pm_lates + 7'd1;
	end
end

///////////////////////   LED   ///////////////////////

// on while loading or held, then blinking with the fields the renderer draws
assign LED_USER = hold ? 1'b1 : dbg[124];

endmodule
