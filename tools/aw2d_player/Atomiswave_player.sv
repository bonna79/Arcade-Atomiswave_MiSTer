//============================================================================
//
//  Atomiswave for MiSTer -- work in progress: the 2D renderer's frame player.
//
//  No CPU, no sound: this build loads a frame image (tools/aw2d_player/mkimg.py makes one from a frame the profiler
//  captured of a game) and has the 2D renderer (rtl/aw2d_lb.sv, rtl/aw2d_core.sv, rtl/aw2d_tex.sv) draw it field
//  after field, at 480i or 240p (rtl/aw2d_sys.sv). It tests the renderer, its memory and its video on the board.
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
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_DV_DE = 0;

assign AUDIO_S   = 1;
assign AUDIO_MIX = 0;
assign AUDIO_L   = 16'd0;
assign AUDIO_R   = 16'd0;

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
// F1 streams the file through the core (any Main_MiSTer); F2 asks Main_MiSTer to put it straight into DDR3 at
// 0x30000000 (where the player expects it) and works the same if Main_MiSTer streams it instead.
localparam CONF_STR = {
	"Atomiswave2D;;",
	"-;",
	"F2,AWP,Load frame,30000000;",
	"F1,AWP,Load frame (streamed);",
	"-;",
	"O[2],Video,480i,240p;",
	"O[3],480i fields,Normal,Swapped;",
	"O[6],480i flicker filter,On,Off;",
	"O[4],HDMI deinterlace,Weave,Bob;",
	"O[5],Diagnostics,On,Off;",
	"-;",
	"O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"O[34:32],Scale,Normal,V-Integer,HV-Integer,Narrower HV-Integer,HV-Integer+;",
	"-;",
	"R0,Reset;",
	"V,v",`BUILD_DATE
};

////////////////////   CLOCKS   ///////////////////

wire clk_sys;           // 81 MHz: everything (pixels 81 / 6 = 13.5 MHz)
wire pll_locked;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.locked(pll_locked)
);

///////////////////////////////////////////////////

wire         ioctl_download;
wire         ioctl_wr;
wire  [15:0] ioctl_index;
wire  [26:0] ioctl_addr;
wire   [7:0] ioctl_dout;
wire         ioctl_wait;

hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),

	.buttons(buttons),
	.status(status),
	.status_menumask({15'd0, direct_video}),
	.forced_scandoubler(forced_scandoubler),
	.direct_video(direct_video),
	.gamma_bus(gamma_bus),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait)
);

///////////////////////   LOAD   ///////////////////////

// A frame image: F1 or F2. A fast-loaded one is in DDR3 when the (empty) download ends; a streamed one is written there
// by aw2d_sys as it comes. Either way the player starts when the download is over.
wire        img_dl = ioctl_download && (ioctl_index[5:0] == 6'd1 || ioctl_index[5:0] == 6'd2);
reg         img_dl_d = 1'b0;
reg         loaded = 1'b0;
always @(posedge clk_sys)
begin
	img_dl_d <= img_dl;
	if (img_dl && !img_dl_d) loaded <= 1'b0;
	if (img_dl_d && !img_dl) loaded <= 1'b1;
end

wire        reset_sw = RESET | status[0] | buttons[1];
reg         hold = 1'b1;
always @(posedge clk_sys) hold <= reset_sw | img_dl | ~pll_locked;

///////////////////////   THE PLAYER   ///////////////////////

wire        ce_pix, hblank, vblank, hsync, vsync, field;
wire [23:0] rgb;
wire [159:0] dbg;
aw2d_sys u_sys
(
	.clk(clk_sys), .rst(~pll_locked), .hold(hold), .go(loaded), .p240(status[2]), .swap(status[3]), .filt(~status[6]),
	.dl_wr(img_dl && ioctl_wr), .dl_addr(ioctl_addr), .dl_data(ioctl_dout), .dl_wait(ioctl_wait), .dl_active(img_dl),
	.ce_pix, .hblank, .vblank, .hsync, .vsync, .field, .rgb, .dbg,
	.ddr_busy(DDRAM_BUSY), .ddr_burst(DDRAM_BURSTCNT), .ddr_addr(DDRAM_ADDR), .ddr_dout(DDRAM_DOUT),
	.ddr_dout_ready(DDRAM_DOUT_READY), .ddr_rd(DDRAM_RD), .ddr_din(DDRAM_DIN), .ddr_be(DDRAM_BE), .ddr_we(DDRAM_WE)
);
assign DDRAM_CLK = clk_sys;

///////////////////////   VIDEO   ///////////////////////

// the diagnostic overlay (OSD Diagnostics, on by default): the bottom 40 lines of each field, five rows of 32 squares,
// green = 1, bit 31 left; what the rows hold is in rtl/aw2d_sys.sv
wire [23:0] ovl_rgb;
aw2d_dbg_overlay u_ovl
(
	.clk(clk_sys), .ce_pix(ce_pix), .enable(!status[5]), .de(!hblank && !vblank), .vsync(vsync),
	.rgb_in(hold ? 24'd0 : rgb), .status(dbg), .rgb_out(ovl_rgb)
);

wire        vga_de_mix;
assign CLK_VIDEO = clk_sys;
assign VGA_F1 = field;
assign VGA_SL = 2'd0;
assign HDMI_BOB_DEINT = status[4];
video_mixer #(.LINE_LENGTH(640), .HALF_DEPTH(0), .GAMMA(1)) video_mixer
(
	.CLK_VIDEO(clk_sys),
	.CE_PIXEL(CE_PIXEL),
	.ce_pix(ce_pix),
	.scandoubler(forced_scandoubler),
	.hq2x(1'b0),
	.gamma_bus(gamma_bus),
	.R(ovl_rgb[23:16]),
	.G(ovl_rgb[15:8]),
	.B(ovl_rgb[7:0]),
	.HSync(hsync),
	.VSync(vsync),
	.HBlank(hblank),
	.VBlank(vblank),
	.HDMI_FREEZE(1'b0),
	.freeze_sync(),
	.VGA_R(VGA_R),
	.VGA_G(VGA_G),
	.VGA_B(VGA_B),
	.VGA_VS(VGA_VS),
	.VGA_HS(VGA_HS),
	.VGA_DE(vga_de_mix)
);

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

///////////////////////   LED   ///////////////////////

// on while loading, then blinking with the fields drawn (dbg[159:152])
assign LED_USER = hold ? 1'b1 : dbg[156];

endmodule
