// SPDX-License-Identifier: GPL-3.0-or-later
//
// aw_guns.sv: the aim of the Atomiswave's two light guns (Sports Shooting USA, Sega Clay Challenge, Ranger Mission,
// Extreme Hunting 1 and 2), from the owner's slapshot-mister core (rtl/ss_guns.sv, itself from seta2-mister's s2_guns.sv,
// after ppriest's gx_guns.sv in the konamigx core and the Zombie Raid guns of his Arcade-Seta_MiSTer); only what the
// machine reads and the picture's size differ.
//
// Each player's aim is a held position v = 0..255 per axis across the picture, moved by
//   the left stick   absolutely, past a dead zone of 8: -128..127 across the picture, which is what Sinden and GUN4IR
//                    guns present
//   the d-pad        two units a field while held
//   the mouse        relatively, for the player the OSD gives it; its left button is the trigger, its right the pump
// The stick's mode, per player (OSD): Auto (an axis pushed to 96 or more moves as the d-pad does -- arcade sticks on
// gamepad encoders; below that, absolutely), Aim (always absolute) or D-pad (any deflection moves as the d-pad).
//
// The machine takes the aim as a place in its 640 x 480 picture (holly_maple.sv, holly_pvr.sv): x = v * 640 / 256,
// y = v * 480 / 256, turned about the centre when the screen is flipped (the crosshair stays where it is aimed).
// Button 1 is the trigger, button 2 the pump. The crosshair (OSD) marks v / 256 of the scan-out's 640 x 240 field.
// The paddle games (Block Pong-Pong) take the held position itself as their controller's analogue axes (pos0, pos1).
`default_nettype none
module aw_guns (
    input  wire        clk,
    input  wire        rst,                 // the guns to the centre
    input  wire [31:0] joy0, joy1,          // joystick_0 / 1: right, left, down, up, button 1, button 2 from bit 0
    input  wire [15:0] ana0, ana1,          // joystick_l_analog_0 / 1: { Y, X }, signed
    input  wire [24:0] mouse,               // hps_io's ps2_mouse: bit 24 toggles a packet, Y positive up
    input  wire  [1:0] mode0, mode1,        // the sticks: 0 Auto, 1 Aim, 2 D-pad
    input  wire  [1:0] ms_who,              // the mouse: 0 P1, 1 P2, 2 off
    input  wire        flip,                // the screen is flipped
    input  wire        fast,                // the d-pad's steps doubled (the paddle games)
    output reg  [18:0] aim0, aim1,          // { y of 480, x of 640 }
    output wire [15:0] pos0, pos1,          // { vy, vx } as held
    output reg   [1:0] trig, pump,          // { P2, P1 }

    // the crosshair, drawn into the picture
    input  wire  [1:0] show,                // bit 0 P1, bit 1 P2
    input  wire        ce,                  // the dot enable of the stream below
    input  wire        hblank, vblank,
    input  wire [23:0] rgb_in,
    output reg  [23:0] rgb_out
);
    // the inputs, registered here
    reg  [31:0] j [0:1];
    reg  [15:0] a [0:1];
    reg  [24:0] ms;
    reg         ms_t, vbl_l;
    always @(posedge clk) begin
        j[0] <= joy0; j[1] <= joy1; a[0] <= ana0; a[1] <= ana1;
        ms <= mouse; ms_t <= ms[24]; vbl_l <= vblank;
    end
    wire       ms_ev  = ms[24] ^ ms_t;
    wire       frame  = vblank && !vbl_l;
    wire [1:0] ms_sel = { ms_who == 2'd1, ms_who == 2'd0 };
    wire [1:0] mode [0:1];
    assign mode[0] = mode0; assign mode[1] = mode1;

    localparam [7:0] DEAD = 8'd8;           // below this the axis is at rest
    localparam [7:0] FULL = 8'd96;          // at or above it, Auto moves as the d-pad

    function [7:0] mag(input [7:0] v);      // of a signed byte
        mag = v[7] ? 8'd0 - v : v;
    endfunction
    function [7:0] step(input [7:0] v, input signed [9:0] d);   // v + d, held to 0..255
        reg signed [10:0] t;
        begin
            t = $signed({3'b000, v}) + {d[9], d};
            step = t < 11'sd0 ? 8'd0 : t > 11'sd255 ? 8'd255 : t[7:0];
        end
    endfunction

    wire signed [9:0] dstep = fast ? 10'sd4 : 10'sd2;
    reg  [7:0] vx [0:1];
    reg  [7:0] vy [0:1];
    reg  [7:0] ax, ay;
    reg        sx, sy, lx, ly;
    reg  [3:0] dir;                         // up, down, left, right
    reg        mg;                          // the mouse moves this gun now
    reg signed [9:0] dx, dy;                // the step: the mouse's, else the d-pad's (one adder an axis)
    integer g;
    always @(posedge clk) begin
        for (g = 0; g < 2; g = g + 1) begin
            ax = a[g][7:0]; ay = a[g][15:8];
            lx = mag(ax) >= DEAD; ly = mag(ay) >= DEAD;
            sx = mode[g] == 2'd2 ? lx : mode[g] == 2'd1 ? 1'b0 : mag(ax) >= FULL;
            sy = mode[g] == 2'd2 ? ly : mode[g] == 2'd1 ? 1'b0 : mag(ay) >= FULL;
            dir = { j[g][3] | (ay[7] & sy), j[g][2] | (!ay[7] & sy),
                    j[g][1] | (ax[7] & sx), j[g][0] | (!ax[7] & sx) };
            mg = ms_ev && ms_sel[g];
            dx = mg ? $signed({ {2{ms[4]}}, ms[15:8] }) : dir[0] ? dstep : -dstep;
            dy = mg ? -$signed({ {2{ms[5]}}, ms[23:16] }) : dir[2] ? dstep : -dstep;
            if (rst) begin
                vx[g] <= 8'h80; vy[g] <= 8'h80;
            end else begin
                if (mg || (dir[1:0] != 2'b00 && frame)) vx[g] <= step(vx[g], dx);
                else if (dir[1:0] == 2'b00 && lx) vx[g] <= ax ^ 8'h80;
                if (mg || (dir[3:2] != 2'b00 && frame)) vy[g] <= step(vy[g], dy);
                else if (dir[3:2] == 2'b00 && ly) vy[g] <= ay ^ 8'h80;
            end
        end
    end

    always @(posedge clk) begin
        trig <= { j[1][4] | (ms_sel[1] & ms[0]), j[0][4] | (ms_sel[0] & ms[0]) };
        pump <= { j[1][5] | (ms_sel[1] & ms[1]), j[0][5] | (ms_sel[0] & ms[1]) };
    end

    // the machine's side: v * 640 / 256 = v * 5 / 2, v * 480 / 256 = v * 15 / 8
    wire [7:0] vx0 = vx[0], vx1 = vx[1], vy0 = vy[0], vy1 = vy[1];
    assign pos0 = { vy0, vx0 };
    assign pos1 = { vy1, vx1 };
    function [18:0] place(input [7:0] x, input [7:0] y);
        reg [7:0]  fx, fy;
        reg [10:0] x5;
        reg [11:0] y15;
        begin
            fx = flip ? ~x : x; fy = flip ? ~y : y;
            x5 = {3'd0, fx} + {1'b0, fx, 2'd0};
            y15 = {fy, 4'd0} - {4'd0, fy};
            place = { y15[11:3], x5[10:1] };
        end
    endfunction
    always @(posedge clk) begin
        aim0 <= place(vx0, vy0);
        aim1 <= place(vx1, vy1);
    end

    // ---------------------------------------------------------- the crosshair
    // the picture's dot / line counters, from the stream's blanks
    reg  [9:0] hc;
    reg  [8:0] vc;
    reg        hbl_l, act_l;
    always @(posedge clk) if (ce) begin
        hbl_l <= hblank;
        if (vblank) vc <= 9'd0;
        else if (hblank && !hbl_l && act_l) vc <= vc + 9'd1;            // the end of a picture line
        hc <= hblank ? 10'd0 : hc + 10'd1;
        act_l <= !hblank && !vblank;
    end

    // v / 256 of the field: x of 640 (as above, not flipped), y of 240. A field's dot is twice as high as wide: the
    // arms are 13 dots and 6 lines, open at the centre. Each distance is one add: the dot's (line's) number plus
    // 13 (6) less the cross's place, held in a register, is 0..26 (0..12) on the cross (2026-12-12, for room: four
    // absolute differences were 240 LUTs).
    function [9:0] x640(input [7:0] v);
        reg [10:0] t;
        begin t = {3'd0, v} + {1'b0, v, 2'd0}; x640 = t[10:1]; end
    endfunction
    function [7:0] y240(input [7:0] v);
        reg [11:0] t;
        begin t = {v, 4'd0} - {4'd0, v}; y240 = t[11:4]; end
    endfunction
    reg  [10:0] kx0, kx1;
    reg  [9:0]  ky0, ky1;
    always @(posedge clk) begin
        kx0 <= 11'd13 - {1'b0, x640(vx0)}; kx1 <= 11'd13 - {1'b0, x640(vx1)};
        ky0 <= 10'd6 - {2'd0, y240(vy0)};  ky1 <= 10'd6 - {2'd0, y240(vy1)};
    end
    function on_cross(input [10:0] kx, input [9:0] ky);
        reg [10:0] e;
        reg [9:0]  f;
        reg        xin, yin, xmid, ymid, xgap, ygap;
        begin
            e = {1'b0, hc} + kx;                    // dx + 13
            f = {1'b0, vc} + ky;                    // dy + 6
            xin  = e[10:5] == 6'd0 && e[4:0] <= 5'd26;
            yin  = f[9:4] == 6'd0 && f[3:0] <= 4'd12;
            xmid = xin && e[4:0] >= 5'd12 && e[4:0] <= 5'd14;       // |dx| <= 1
            ymid = yin && f[3:0] == 4'd6;                           // dy = 0
            xgap = e[4:0] >= 5'd10 && e[4:0] <= 5'd16;              // |dx| <= 3
            ygap = f[3:0] >= 4'd5 && f[3:0] <= 4'd7;                // |dy| <= 1
            on_cross = (xmid && yin && !ygap) || (ymid && xin && !xgap);
        end
    endfunction

    wire c0 = show[0] && on_cross(kx0, ky0);
    wire c1 = show[1] && on_cross(kx1, ky1);
    always @* begin
        rgb_out = rgb_in;
        if (!hblank && !vblank) begin
            if (c0) rgb_out = 24'hff2020;
            else if (c1) rgb_out = 24'h20ff20;
        end
    end

    initial begin
        vx[0] = 8'h80; vx[1] = 8'h80; vy[0] = 8'h80; vy[1] = 8'h80;
        hc = 10'd0; vc = 9'd0; hbl_l = 1'b0; act_l = 1'b0; trig = 2'b00; pump = 2'b00;
    end
endmodule
`default_nettype wire
