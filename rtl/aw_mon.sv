// Live monitor (2026-12-18): one text line a field on the HPS UART (Linux /dev/ttyS1, 115200 8N1), for
// tools/monitor (the Mac's "Atomiswave Monitor.command" reads it over ssh). Each line, in hex, at the vertical blank's
// start (seq first, all fields of the field just ended):
//   AW seq pic lates rclk rend bld rst pc mem clk
//   seq   8 bits   the line's number (a line skipped shows as a gap)
//   pic   8 bits   the shown picture's number (holly_pvr: +1 at each swap)
//   lates 8 bits   holly_pvr's count of blanks a drawing ran into
//   rclk  24 bits  the clocks the last finished picture took the renderer (clk_sys)
//   rend  24 bits  clocks of this field the renderer was drawing
//   bld   24 bits  clocks of this field the list builder had a picture (the CPU sending its geometry)
//   rst   24 bits  clocks from the blank to the first drawing start in the field (FFFFFF: none)
//   pc    32 bits  the CPU's last retired PC at the blank
//   mem   32 bits  aw_bus's CPU DDR3 line read word (dbg3) at the blank
//   clk   2 bits   the OSD's CPU clock (0 73.6, 1 90, 2 101, 3 115.7 MHz), then the elastic vblank (0/1); a trial build with
//                    a 1 before them: 0 75, 1 100, 2 109.1, 3 120 MHz (the 125 MHz trial's: 73.5, 104, 113.6, 125)
// A field is 81 MHz / 59.94 = 1,351,350 clk_sys clocks.
module aw_mon #(
    parameter DIV = 703             // 81 MHz / 115200
) (
    input  logic        clk,
    input  logic        vblank,
    input  logic [255:0] dbg,
    input  logic [31:0] dbg3,
    input  logic  [1:0] cpu_clk,
    input  logic        elastic,
    output logic        txd
);
    wire  [7:0] pic   = dbg[7:0];
    wire        rendering = dbg[32];
    wire        building  = dbg[33];
    wire [23:0] rclk  = dbg[111:88];
    wire  [7:0] lates = dbg[119:112];
    wire [31:0] pc    = dbg[255:224];

    logic        vb_d = 1'b0, r_d = 1'b0;
    logic [23:0] t = 24'd0, c_rend = 24'd0, c_bld = 24'd0, c_rst = 24'hFFFFFF;
    logic  [7:0] seq = 8'd0;
    // the line's values, taken at the blank
    logic [191:0] snap;             // pic lates rclk rend bld rst pc mem (8+8+24+24+24+24+32+32 = 176) + 16 spare
    logic  [3:0] snap_c;
    logic  [7:0] snap_seq;

    // the sender: 45 characters, from a counter (no buffer)
    logic  [5:0] ch = 6'd0;
    logic        sending = 1'b0;
    logic  [9:0] bd = 10'd0;
    logic  [3:0] bit_n = 4'd0;
    logic  [9:0] sh = 10'h3FF;
    logic        go = 1'b0;

    function automatic logic [7:0] hx(input logic [3:0] v);
        hx = v < 4'd10 ? 8'h30 + {4'd0, v} : 8'h41 + {4'd0, v} - 8'd10;
    endfunction
    // character k of the line: "AW " seq(2) ' ' pic(2) ' ' lates(2) ' ' rclk(6) ' ' rend(6) ' ' bld(6) ' ' rst(6) ' '
    // pc(8) ' ' mem(8) ' ' clk(1) '\n'
    logic [7:0] c;
    always_comb begin
        case (ch)
            6'd0: c = "A"; 6'd1: c = "W"; 6'd2: c = " ";
            6'd3: c = hx(snap_seq[7:4]); 6'd4: c = hx(snap_seq[3:0]); 6'd5: c = " ";
            6'd6: c = hx(snap[175:172]); 6'd7: c = hx(snap[171:168]); 6'd8: c = " ";
            6'd9: c = hx(snap[167:164]); 6'd10: c = hx(snap[163:160]); 6'd11: c = " ";
            6'd12: c = hx(snap[159:156]); 6'd13: c = hx(snap[155:152]); 6'd14: c = hx(snap[151:148]);
            6'd15: c = hx(snap[147:144]); 6'd16: c = hx(snap[143:140]); 6'd17: c = hx(snap[139:136]); 6'd18: c = " ";
            6'd19: c = hx(snap[135:132]); 6'd20: c = hx(snap[131:128]); 6'd21: c = hx(snap[127:124]);
            6'd22: c = hx(snap[123:120]); 6'd23: c = hx(snap[119:116]); 6'd24: c = hx(snap[115:112]); 6'd25: c = " ";
            6'd26: c = hx(snap[111:108]); 6'd27: c = hx(snap[107:104]); 6'd28: c = hx(snap[103:100]);
            6'd29: c = hx(snap[99:96]);   6'd30: c = hx(snap[95:92]);   6'd31: c = hx(snap[91:88]);   6'd32: c = " ";
            6'd33: c = hx(snap[87:84]);   6'd34: c = hx(snap[83:80]);   6'd35: c = hx(snap[79:76]);
            6'd36: c = hx(snap[75:72]);   6'd37: c = hx(snap[71:68]);   6'd38: c = hx(snap[67:64]);   6'd39: c = " ";
            6'd40: c = hx(snap[63:60]);   6'd41: c = hx(snap[59:56]);   6'd42: c = hx(snap[55:52]);
            6'd43: c = hx(snap[51:48]);   6'd44: c = hx(snap[47:44]);   6'd45: c = hx(snap[43:40]);
            6'd46: c = hx(snap[39:36]);   6'd47: c = hx(snap[35:32]);   6'd48: c = " ";
            6'd49: c = hx(snap[31:28]);   6'd50: c = hx(snap[27:24]);   6'd51: c = hx(snap[23:20]);
            6'd52: c = hx(snap[19:16]);   6'd53: c = hx(snap[15:12]);   6'd54: c = hx(snap[11:8]);
            6'd55: c = hx(snap[7:4]);     6'd56: c = hx(snap[3:0]);     6'd57: c = " ";
            6'd58: c = hx(snap_c);        6'd59: c = 8'h0A;
            default: c = 8'h0A;
        endcase
    end

    always_ff @(posedge clk) begin
        vb_d <= vblank;
        r_d  <= rendering;
        go   <= 1'b0;
        if (vblank && !vb_d) begin
            // the field ends: its values to the line, the counters to 0
            if (!sending) begin
                snap     <= {16'd0, pic, lates, rclk, c_rend, c_bld, c_rst, pc, dbg3};
                snap_c   <= {1'b1, cpu_clk, elastic};
                snap_seq <= seq;
                go       <= 1'b1;
            end
            seq    <= seq + 8'd1;
            t      <= 24'd0;
            c_rend <= 24'd0;
            c_bld  <= 24'd0;
            c_rst  <= 24'hFFFFFF;
        end
        else begin
            if (t != 24'hFFFFFF) t <= t + 24'd1;
            if (rendering && c_rend != 24'hFFFFFF) c_rend <= c_rend + 24'd1;
            if (building && c_bld != 24'hFFFFFF) c_bld <= c_bld + 24'd1;
            if (rendering && !r_d && c_rst == 24'hFFFFFF) c_rst <= t;
        end
        // the UART: start bit, 8 data bits (LSB first), stop bit
        if (go) begin sending <= 1'b1; ch <= 6'd0; bit_n <= 4'd0; bd <= 10'd0; sh <= 10'h3FF; end
        else if (sending) begin
            if (bd != 10'd0) bd <= bd - 10'd1;
            else begin
                bd <= DIV[9:0] - 10'd1;
                if (bit_n == 4'd0) begin
                    sh <= {1'b1, c, 1'b0};          // stop, data, start (sent from bit 0)
                    bit_n <= 4'd10;
                end
                else begin
                    sh <= {1'b1, sh[9:1]};
                    bit_n <= bit_n - 4'd1;
                    if (bit_n == 4'd1) begin
                        if (ch == 6'd59) sending <= 1'b0;
                        else ch <= ch + 6'd1;
                    end
                end
            end
        end
    end
    // the line: sh[0] while a character is going out, else idle high. The first bit (start) is put out with the load,
    // so sh's bit 0 is the bit of the current period.
    assign txd = sending && bit_n != 4'd0 ? sh[0] : 1'b1;
endmodule
