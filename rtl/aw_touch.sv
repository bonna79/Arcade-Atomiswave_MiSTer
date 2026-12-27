// SPDX-License-Identifier: GPL-3.0-or-later
//
// aw_touch.sv: Victory Furlong's touch panel. The game reads a serial touch controller on the SH-4's SCIF (9600 baud;
// its receive interrupt takes a character at a time into a ring, sh4_periph.sv's receive FIFO here); neither Flycast
// nor MAME has it, so this follows the game's own driver (work/exp/inputs/RESEARCH.md: its packet reader at
// 0x8C2FE0BC, the parser at 0x8C2FE1B6). A touch packet is ten characters:
//   'U' 'T' status, X (low, high), Y (low, high), Z (low, high), sum = (0xAA + the nine before) & 0xFF
// status 0x01 the first touch, 0x02 still touching, 0x04 let go (sent once: a second would read as a new touch);
// X 0..4095 left to right, Y 0..4095 bottom to top (the game: x = X * 640 / 4096, y = 480 - Y * 480 / 4096).
// The touch is aw_guns.sv's player 1 position (pos: { vy, vx }, 0..255 down and across the picture, as the crosshair
// shows it; turned about the centre when the screen is flipped, as the game sees it) and its trigger (button 1, or the
// mouse's left button). One packet a field while touching and one when let go, made at vblank on the machine's clock
// and held; a toggle tells the CPU's clock, which sends its ten characters one a clock (rx_*) while the packet holds.
// A packet that reached the game's ring only in part when it polls is lost there, and the next one stands in for it.
`default_nettype none
module aw_touch (
    input  wire        clk,                 // the machine's
    input  wire        rst,                 // no touch (not a touch game)
    input  wire [15:0] pos,                 // { vy, vx }
    input  wire        touch,
    input  wire        flip,
    input  wire        vblank,
    input  wire        clk_cpu,
    output reg         rx_valid,            // a character for SCIF (clk_cpu)
    output reg   [7:0] rx_data
);
    reg         vbl_l = 1'b0, tch_d = 1'b0, tog = 1'b0;
    reg  [79:0] pkt = 80'd0;
    wire        frame = vblank && !vbl_l;
    function [79:0] mk(input [7:0] st, input [7:0] vx, input [7:0] vy);
        reg [11:0] x, y;
        reg [7:0]  s;
        begin
            x = {vx, 4'h8};
            y = {~vy, 4'h8};
            s = 8'hAA + 8'h55 + 8'h54 + st + x[7:0] + {4'd0, x[11:8]} + y[7:0] + {4'd0, y[11:8]} + 8'h80;
            mk = {s, 8'h00, 8'h80, 4'd0, y[11:8], y[7:0], 4'd0, x[11:8], x[7:0], st, 8'h54, 8'h55};
        end
    endfunction
    always @(posedge clk) begin
        vbl_l <= vblank;
        if (rst) tch_d <= 1'b0;
        else if (frame) begin
            if (touch || tch_d) begin
                pkt <= mk(touch ? (tch_d ? 8'h02 : 8'h01) : 8'h04, flip ? ~pos[7:0] : pos[7:0], flip ? ~pos[15:8] : pos[15:8]);
                tog <= !tog;
            end
            tch_d <= touch;
        end
    end

    // the CPU's side: the toggle through two flip-flops, then the held packet's characters, the first one first
    reg  [2:0] ts = 3'd0;
    reg  [3:0] k = 4'd0;
    reg        busy = 1'b0;
    always @(posedge clk_cpu) begin
        ts <= {ts[1:0], tog};
        rx_valid <= 1'b0;
        if (ts[2] ^ ts[1]) begin k <= 4'd0; busy <= 1'b1; end
        else if (busy) begin
            rx_valid <= 1'b1;
            rx_data <= pkt[8 * k +: 8];
            k <= k + 4'd1;
            if (k == 4'd9) busy <= 1'b0;
        end
    end
endmodule
`default_nettype wire
