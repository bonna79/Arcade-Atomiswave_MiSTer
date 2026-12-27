// aica_vregs.sv: what one AICA voice's registers mean, as Flycast derives it on a register write (sim/aica/voice.h:
// updateSA, updateLoop, updateStreamStep, updatePitch, updateAEG, updateFEG, updateAtts, updateDSPMix), and the
// voice's LFO (updateLFO on a write to its register, lfoStep once a sample while the voice plays). The derived values
// are pure functions of the registers, so the voice engine works them out from the registers for each voice each
// sample instead of keeping them; only the LFO has state.
//
// Combinational, apart from the LFO's next state (lfo_* outputs for the given inputs; the caller stores them).
`default_nettype none
module aica_vregs (
    input  logic [15:0] r [0:17],       // the voice's registers +00 .. +44 (16 bits each, 4-byte steps)
    // the LFO's state, and what happens to it this time: reload (its register was written), step (a sample)
    input  logic [9:0]  lfo_cnt,
    input  logic [7:0]  lfo_st,
    input  logic        lfo_reload,
    input  logic        lfo_step,
    output logic [9:0]  n_lfo_cnt,
    output logic [7:0]  n_lfo_st,
    output logic [7:0]  alfo,
    output logic [10:0] plfo,
    // the derived values
    output logic [2:0]  fmt,            // 0 PCM16, 1 PCM8, 2 ADPCM, 3 ADPCM long, 4 noise
    output logic [22:0] sa,
    output logic [15:0] lsa, lea,
    output logic        lpctl, lpslnk, kyonb, voff,
    output logic [17:0] rate,
    output logic [31:0] att_rate, d1_rate, d2_rate, rr_rate,
    output logic [9:0]  decay2,
    output logic        feg_on,
    output logic signed [12:0] q,
    output logic [31:0] feg_rate [0:3],  // attack, decay 1, decay 2, release
    output logic [12:0] flv [0:4],
    // the rates of the envelopes' states now (2026-12-19, room: one table and one key scaling each, the rate's 5 bits
    // picked first; the voice engine used the four of each by state)
    input  logic [1:0]  aeg_st, feg_st,
    output logic [31:0] aeg_r, feg_r,
    output logic [9:0]  att_l, att_r, att_d,
    output logic [3:0]  isel
);
`include "aica_tables.svh"
    function automatic signed [12:0] qtab(input logic [4:0] i);
        case (i)
            5'd0: qtab = 2048;   5'd1: qtab = 1536;   5'd2: qtab = 1024;   5'd3: qtab = 512;    5'd4: qtab = 0;
            5'd5: qtab = -256;   5'd6: qtab = -512;   5'd7: qtab = -768;   5'd8: qtab = -1024;  5'd9: qtab = -1280;
            5'd10: qtab = -1536; 5'd11: qtab = -1792; 5'd12: qtab = -2048; 5'd13: qtab = -2176; 5'd14: qtab = -2304;
            5'd15: qtab = -2432; 5'd16: qtab = -2560; 5'd17: qtab = -2688; 5'd18: qtab = -2816; 5'd19: qtab = -2944;
            5'd20: qtab = -3072; 5'd21: qtab = -3136; 5'd22: qtab = -3200; 5'd23: qtab = -3264; 5'd24: qtab = -3328;
            5'd25: qtab = -3392; 5'd26: qtab = -3456; 5'd27: qtab = -3520; 5'd28: qtab = -3584; 5'd29: qtab = -3648;
            5'd30: qtab = -3712; default: qtab = -3776;
        endcase
    endfunction
    function automatic [7:0] send(input logic [3:0] i);       // 255, 112, 104, ... 8, 0
        send = (i == 4'd0) ? 8'd255 : 8'(8'd120 - {i, 3'b000});
    endfunction

    // fields
    wire [1:0]  pcms   = r[0][8:7];
    wire        ssctl  = r[0][10];
    wire [3:0]  krs    = r[5][13:10];
    wire [9:0]  fns    = r[6][9:0];
    wire [3:0]  oct    = r[6][14:11];
    wire [2:0]  alfos  = r[7][2:0];
    wire [1:0]  alfows = r[7][4:3];
    wire [2:0]  plfos  = r[7][7:5];
    wire [1:0]  plfows = r[7][9:8];
    wire [4:0]  lfof   = r[7][14:10];
    wire        lfore  = r[7][15];
    wire [4:0]  qreg   = r[10][4:0];
    wire        lpoff  = r[10][5];
    wire [7:0]  tl     = r[10][15:8];

    // the effective rate with key rate scaling (§8), as caique-rtl measured it on the chip (all 320 combinations; Flycast
    // differs): a rate of 0 holds; k = KRS + OCT adds 2 * min(k, 15) + FNS[9] when k is 0 or more, nothing below
    function automatic [5:0] eff(input logic [4:0] rr);
        logic signed [7:0] e, k;
        e = {2'b00, rr, 1'b0};
        if (krs != 4'hf && rr != 5'd0) begin
            k = $signed({4'd0, krs}) + $signed({4'd0, oct ^ 4'd8}) - 8'sd8;   // KRS + OCT as -8..22
            if (k >= 8'sd0) e = e + {7'd0, fns[9]} + ((k > 8'sd15) ? 8'sd30 : (k <<< 1));
        end
        eff = (e > 8'sd63) ? 6'd63 : 6'(e);
    endfunction

    always_comb begin
        fmt    = ssctl ? 3'd4 : {1'b0, pcms};
        sa     = {r[0][6:0], r[1]};
        if (pcms == 2'd0) sa[0] = 1'b0;
        lsa    = r[2]; lea = r[3];
        lpctl  = r[0][9]; lpslnk = r[5][14]; kyonb = r[0][14]; voff = r[10][6];
        rate   = {7'd0, 1'b1, fns};
        if (oct[3]) rate = rate >> (5'd16 - {1'b0, oct}); else rate = rate << oct;
        att_rate = aeg_att(eff(r[4][4:0]));
        d1_rate  = aeg_dsr(eff(r[4][10:6]));
        d2_rate  = aeg_dsr(eff(r[4][15:11]));
        rr_rate  = aeg_dsr(eff(r[5][4:0]));
        decay2   = {r[5][9:5], 5'd0};
        for (int i = 0; i < 5; i++) flv[i] = r[11 + i][12:0];
        feg_on = !lpoff && (flv[0] < 13'h1ff8 || flv[1] < 13'h1ff8 || flv[2] < 13'h1ff8 || flv[3] < 13'h1ff8 ||
                            flv[4] < 13'h1ff8 || qreg != 5'd4);
        q = qtab(qreg);
        feg_rate[0] = aeg_dsr(eff(r[16][12:8]));    // FAR
        feg_rate[1] = aeg_dsr(eff(r[16][4:0]));     // FD1R
        feg_rate[2] = aeg_dsr(eff(r[17][12:8]));    // FD2R
        feg_rate[3] = aeg_dsr(eff(r[17][4:0]));     // FRR
        begin
            logic [4:0] ac, fc;
            ac = (aeg_st == 2'd0) ? r[4][4:0] : (aeg_st == 2'd1) ? r[4][10:6] : (aeg_st == 2'd2) ? r[4][15:11] : r[5][4:0];
            aeg_r = (aeg_st == 2'd0) ? aeg_att(eff(ac)) : aeg_dsr(eff(ac));
            fc = (feg_st == 2'd0) ? r[16][12:8] : (feg_st == 2'd1) ? r[16][4:0] : (feg_st == 2'd2) ? r[17][12:8] : r[17][4:0];
            feg_r = aeg_dsr(eff(fc));
        end
        begin
            logic [9:0] full, pan;
            full = (voff ? 10'd0 : {2'd0, tl}) + {2'd0, send(r[9][11:8])};
            pan  = full + {2'd0, send(~r[9][3:0])};
            if (r[9][4]) begin att_l = full; att_r = pan; end else begin att_l = pan; att_r = full; end
            att_d = (voff ? 10'd0 : {2'd0, tl}) + {2'd0, send(r[8][7:4])};
        end
        isel = r[8][3:0];
    end

    // the LFO (§9)
    logic [9:0] start;
    always_comb begin
        if (alfows == 2'd3 && plfows == 2'd3) start = 10'd1;
        else begin
            logic [2:0] s;
            logic [1:0] m;
            logic [7:0] g;
            s = lfof[4:2]; m = ~lfof[1:0]; g = 8'd128 >> s;
            start = 10'(({2'd0, g} - 10'd1) << 2) + 10'(g) * 10'({1'b0, m} + 3'd1);
        end
    end
    function automatic [7:0] wave(input logic [1:0] ws, input logic [7:0] s);
        logic [31:0] t;
        case (ws)
            2'd0: wave = s;
            2'd1: wave = s[7] ? 8'd255 : 8'd0;
            2'd2: wave = {(s[6:0] ^ (s[7] ? 7'h7f : 7'h00)), 1'b0};
            default: begin t = {24'd0, s} * 32'h41C64E6D + 32'h3039; wave = t[7:0]; end
        endcase
    endfunction
    always_comb begin
        n_lfo_cnt = lfo_cnt; n_lfo_st = lfo_st;
        if (lfo_reload) begin
            n_lfo_cnt = start;
            if (lfore) n_lfo_st = 8'd0;
        end else if (lfo_step) begin
            if (lfo_cnt == 10'd1) begin n_lfo_st = lfo_st + 8'd1; n_lfo_cnt = start; end
            else n_lfo_cnt = lfo_cnt - 10'd1;
        end
        alfo = wave(alfows, n_lfo_st) >> (4'd8 - {1'b0, alfos});
        plfo = plfo_scale(plfos, wave(plfows, n_lfo_st));
    end
endmodule
`default_nettype wire
