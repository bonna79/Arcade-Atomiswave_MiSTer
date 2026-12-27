// SPDX-License-Identifier: GPL-3.0-or-later
//
// aw_track.sv: Sega Bass Fishing Challenge's two trackballs, which the game reads as Dreamcast mice on Maple buses 2
// and 3 (holly_maple.sv; Flycast's maple_cfg.cpp gives the game two maple_mouse devices there). Each player's motion
// since the game last read it is held here, -511..511 an axis (Flycast's mo_cvt range), and emptied when the game
// reads it (take: holly_maple.sv writes the condition word), so no motion is lost when the game's frame rate drops.
// It is moved by
//   the mouse     for the player the OSD's "Mouse aims" gives it: X right positive, Y down positive (PS/2's Y is up
//                 positive), as Flycast's GetMouseInput
//   the left stick once a field, past a dead zone of 8: the deflection / 8 (up to 15 counts a field), Y down positive
//   the d-pad or a digital stick (an arcade cabinet's) once a field while held: 4 counts a field at first, one more
//                 every 4 fields held, up to 15 (full speed after 44 fields, about 0.75 s); added to the left stick's
//                 (Atomiswave.sv gives the game no controller directions: its cabinet has none, see trkpad)
// The game takes the direction and the speed of the motion (both axes).
`default_nettype none
module aw_track (
    input  wire        clk,
    input  wire        rst,                 // both still
    input  wire [15:0] ana0, ana1,          // joystick_l_analog_0 / 1: { Y, X }, signed
    input  wire  [3:0] dp0, dp1,            // joystick_0 / 1 [3:0]: { up, down, left, right }
    input  wire [24:0] mouse,               // hps_io's ps2_mouse: bit 24 toggles a packet, Y positive up
    input  wire  [1:0] ms_who,              // the mouse: 0 P1, 1 P2, 2 off
    input  wire        vblank,
    input  wire  [1:0] take,                // the game read the player's motion (holly_maple.sv, buses 2 and 3)
    output wire [31:0] xy0, xy1             // { Y, X }, each 0x200 + the motion (Flycast's mouse condition axes)
);
    reg  [15:0] a [0:1];
    reg   [3:0] dq [0:1];
    reg  [24:0] ms;
    reg         ms_t, vbl_l;
    always @(posedge clk) begin
        a[0] <= ana0; a[1] <= ana1; dq[0] <= dp0; dq[1] <= dp1;
        ms <= mouse; ms_t <= ms[24]; vbl_l <= vblank;
    end
    wire       ms_ev = ms[24] ^ ms_t;
    wire       frame = vblank && !vbl_l;
    wire [1:0] ms_sel = { ms_who == 2'd1, ms_who == 2'd0 };

    // a stick axis's count a field: past the dead zone, its value / 8 (signed, rounded towards zero)
    function signed [9:0] stk(input [7:0] v);
        reg [7:0] m;
        begin
            m = v[7] ? 8'd0 - v : v;
            stk = (m < 8'd8) ? 10'sd0 : v[7] ? -$signed({5'd0, m[7:3]}) : $signed({5'd0, m[7:3]});
        end
    endfunction
    // c + d, held to -511..511
    function signed [9:0] acc(input signed [9:0] c, input signed [9:0] d);
        reg signed [10:0] t;
        begin
            t = {c[9], c} + {d[9], d};
            acc = t > 11'sd511 ? 10'sd511 : t < -11'sd511 ? -10'sd511 : t[9:0];
        end
    endfunction

    // the d-pad's count a field: 4 + (fields held) / 4, at most 15; its sign by the direction (Y down positive)
    reg   [5:0] hold [0:1];             // fields the d-pad has been held (to 44)
    function signed [9:0] dpc(input pos, input neg, input [5:0] h);
        reg [4:0] v;
        begin
            v = 5'd4 + {1'b0, h[5:2]};
            if (v > 5'd15) v = 5'd15;
            dpc = pos ? $signed({5'd0, v}) : neg ? -$signed({5'd0, v}) : 10'sd0;
        end
    endfunction

    reg signed [9:0] mx [0:1];
    reg signed [9:0] my [0:1];
    reg signed [9:0] dx, dy;
    reg              mg;
    integer p;
    always @(posedge clk) begin
        for (p = 0; p < 2; p = p + 1) begin
            mg = ms_ev && ms_sel[p];
            dx = mg ? $signed({ms[4], ms[4], ms[15:8]}) : frame ? stk(a[p][7:0]) + dpc(dq[p][0], dq[p][1], hold[p]) : 10'sd0;
            dy = mg ? -$signed({ms[5], ms[5], ms[23:16]}) : frame ? stk(a[p][15:8]) + dpc(dq[p][2], dq[p][3], hold[p]) : 10'sd0;
            if (rst) begin
                mx[p] <= 10'sd0; my[p] <= 10'sd0; hold[p] <= 6'd0;
            end else begin
                if (frame) hold[p] <= (dq[p] == 4'd0) ? 6'd0 : (hold[p] < 6'd44) ? hold[p] + 6'd1 : hold[p];
                // read: what moved meanwhile (this clock's) is the next read's
                mx[p] <= acc(take[p] ? 10'sd0 : mx[p], dx);
                my[p] <= acc(take[p] ? 10'sd0 : my[p], dy);
            end
        end
    end
    // 0x200 + v, v in -511..511: 1..1023
    function [15:0] ofs(input signed [9:0] v);
        ofs = {6'd0, ~v[9], v[8:0]};
    endfunction
    assign xy0 = { ofs(my[0]), ofs(mx[0]) };
    assign xy1 = { ofs(my[1]), ofs(mx[1]) };
endmodule
`default_nettype wire
