// aica_vstep.sv: one AICA voice's address step and sample fetch for one output sample, as Flycast computes them
// (sim/aica/voice.h, Voice::streamStep and Voice::decode): the step from the pitch (and the pitch LFO), each whole
// sample stepped over with the loop and end rules, and the two samples the next output interpolates between, read
// from wave memory: 16-bit or 8-bit PCM at the last position only, ADPCM decoded at every position (both modes,
// with the predictor saved and restored at the loop start), or the noise generator.
//
// A step without a fetch takes a clock; a fetch waits for the memory (rd_req held until rd_ack). The ten games
// step at most a few samples per output sample, so a voice takes a few clocks plus its fetches.
`default_nettype none
module aica_vstep (
    input  logic               clk,
    input  logic               rst,
    input  logic               start,
    input  logic               kon,            // key-on: no step, just decode position 0 (the state given reset)
    // settings: format (0 PCM16, 1 PCM8, 2 ADPCM, 3 ADPCM long, 4 noise), start address, loop, pitch
    input  logic [2:0]         fmt,
    input  logic [22:0]        sa,
    input  logic [15:0]        lsa, lea,
    input  logic               lpctl, lpslnk,
    input  logic [17:0]        rate,           // 1024 | FNS, shifted by OCT
    input  logic [10:0]        plfo,           // the pitch LFO's step (1024: none)
    input  logic [1:0]         aeg_state,      // after this sample's envelope step
    // the voice's state
    input  logic [16:0]        ca,
    input  logic [9:0]         frac,
    input  logic signed [15:0] s0, s1,
    input  logic [14:0]        quant, ls_quant,
    input  logic signed [15:0] ls_prev,
    input  logic               in_loop, looped,
    input  logic [31:0]        noise,
    // wave memory: a byte (rd_byte) or the aligned 16-bit word at rd_addr
    output logic               rd_req,
    output logic [20:0]        rd_addr,
    output logic               rd_byte,
    input  logic               rd_ack,
    input  logic [15:0]        rd_data,
    output logic               done,
    output logic [16:0]        n_ca,
    output logic [9:0]         n_frac,
    output logic signed [15:0] n_s0, n_s1,
    output logic [14:0]        n_quant, n_ls_quant,
    output logic signed [15:0] n_ls_prev,
    output logic               n_in_loop, n_looped,
    output logic [31:0]        n_noise,
    output logic               n_decay1,       // LPSLNK moved the envelope from attack to decay 1
    output logic               n_disable       // the voice ended (its envelope goes to release)
);
    localparam logic [2:0] PCM16 = 3'd0, PCM8 = 3'd1, ADPCM = 3'd2, ADPCM_LONG = 3'd3, NOISE = 3'd4;
    localparam logic [1:0] ATTACK = 2'd0, RELEASE = 2'd3;

    typedef enum logic [3:0] { T_IDLE, T_RATE, T_STEP, T_DEC, T_RD0, T_RD1, T_NZ, T_DONE } st_t;
    st_t st;

    logic [10:0]  n;                    // whole steps left (up to 291 with the pitch LFO: 9 bits suffice, 11 kept)
    logic [1:0]   aeg;
    logic [16:0]  c;                    // the address being decoded, and the next one
    logic [16:0]  nx;
    logic         last;
    logic         second;               // reading the second sample (s1)
    logic [14:0]  q;                    // the predictor's step being used for the next decode
    logic signed [15:0] prev;
    logic [16:0]  lea_e;                // the loop end in use (mode 3 aligns it up to 4), set at start
    // A decode's new step (q, n_quant) is taken the clock after its read (T_RD1, which always follows T_RD0) from the
    // nibble kept here: the step's scale select and multiply then start from registers, not from the wave memory's
    // data (a system clock path, 2026-12-04). Nothing reads q or n_quant in between; T_RD1's own load of the loop
    // start's predictor still comes after it.
    logic [2:0]   nb_d;
    logic         qd;
    // The sample's decode too (2026-12-05: one placement of `20261205q` missed the system clock by 0.40 ns from the wave
    // memory's data through the step's three adds and the predictor's add): the whole nibble is kept (nb4_d) and the
    // sample decoded in T_RD1, from q and prev as T_RD0 saw them (nothing writes them in T_RD0 now). Two of the three
    // adds are made ahead from q, a clock after it is set (dq1, dq3: q is written in T_DEC or T_RD1, at least a clock
    // before the T_RD1 that decodes with it), so the nibble chooses among sums and one add is left before the predictor's.
    logic [3:0]   nb4_d;
    logic         sd;
    logic [18:0]  dq1, dq3;             // (q >> 3) + (q >> 2), (q >> 1) + q
    always_ff @(posedge clk) begin
        dq1 <= 19'(q >> 3) + 19'(q >> 2);
        dq3 <= 19'(q >> 1) + 19'(q);
    end
    wire  [28:0]  inc = rate * plfo;
    // the read's address: c's in T_DEC, nx's in T_RD1 (2026-12-17, room: one adder for both and the three formats, not
    // six; the same address)
    logic [16:0]  ra_p;
    logic [20:0]  ra;
    always_comb begin
        ra_p = (st == T_RD1) ? nx : c;
        ra = sa[20:0] + ((fmt == PCM16) ? 21'({ra_p, 1'b0}) : (fmt == PCM8) ? 21'(ra_p) : 21'(ra_p[16:1]));
        if (fmt == PCM16) ra[0] = 1'b0;
    end

    // one ADPCM decode: the new sample and the new predictor step
    function automatic [30:0] dec(input logic [3:0] nb, input logic signed [15:0] p, input logic [14:0] qq);
        logic [18:0] diff;
        logic signed [17:0] o;
        logic [24:0] nq;
        logic [9:0]  qs;
        // each term shifted on its own (caique-rtl's measurement of the chip; Flycast's (2n + 1) * step >> 3 is up to 3 more)
        diff = 19'(qq >> 3) + (nb[0] ? 19'(qq >> 2) : 19'd0) + (nb[1] ? 19'(qq >> 1) : 19'd0) + (nb[2] ? 19'(qq) : 19'd0);
        if (diff > 19'h7fff) diff = 19'h7fff;
        o = nb[3] ? 18'(p) - 18'(diff) : 18'(p) + 18'(diff);
        if (o > 18'sd32767) o = 18'sd32767; else if (o < -18'sd32768) o = -18'sd32768;
        case (nb[2:0])
            3'd4: qs = 10'h133; 3'd5: qs = 10'h199; 3'd6: qs = 10'h200; 3'd7: qs = 10'h266; default: qs = 10'h0e6;
        endcase
        nq = (qq * qs) >> 8;
        if (nq < 25'd127) nq = 25'd127; else if (nq > 25'd24576) nq = 25'd24576;
        dec = {nq[14:0], o[15:0]};
    endfunction
    // the sample of dec, from the sums made ahead: the same four terms, each shifted on its own
    function automatic logic signed [15:0] dec_s(input logic [3:0] nb, input logic signed [15:0] p, input logic [14:0] qq,
                                                 input logic [18:0] s1, input logic [18:0] s3);
        logic [18:0] x, y, diff;
        logic signed [17:0] o;
        x = nb[0] ? s1 : 19'(qq >> 3);
        case (nb[2:1])
            2'd0: y = 19'd0; 2'd1: y = 19'(qq >> 1); 2'd2: y = 19'(qq); default: y = s3;
        endcase
        diff = x + y;
        if (diff > 19'h7fff) diff = 19'h7fff;
        o = nb[3] ? 18'(p) - 18'(diff) : 18'(p) + 18'(diff);
        if (o > 18'sd32767) o = 18'sd32767; else if (o < -18'sd32768) o = -18'sd32768;
        dec_s = o[15:0];
    endfunction

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            st <= T_IDLE; rd_req <= 1'b0; qd <= 1'b0; sd <= 1'b0;
        end else case (st)
            T_IDLE: if (start) begin
                n_ca <= ca; n_s0 <= s0; n_s1 <= s1; n_quant <= quant; n_ls_quant <= ls_quant; n_ls_prev <= ls_prev;
                n_in_loop <= in_loop; n_looped <= looped; n_noise <= noise; n_decay1 <= 1'b0; n_disable <= 1'b0;
                aeg <= aeg_state;
                lea_e <= (fmt == ADPCM_LONG) ? (({1'b0, lea} + 17'd3) & ~17'd3) : {1'b0, lea};
                st <= T_RATE;
            end
            T_RATE: if (kon) begin
                n_frac <= frac; c <= 17'd0; last <= 1'b1; n <= 11'd0;
                st <= T_DEC;
            end else begin
                logic [28:0] sf;
                sf = {19'd0, frac} + (inc >> 10);
                n <= sf[20:10]; n_frac <= sf[9:0];      // (nonblocking: Verilator 5 mis-simulated the blocking form)
                st <= (sf[20:10] == 11'd0) ? T_DONE : T_STEP;
            end
            T_STEP: begin          // one whole sample on: the loop and end rules
                logic [16:0] a;
                logic        dis;
                a = n_ca + 17'd1; dis = 1'b0;
                if (lpslnk && aeg == ATTACK && a >= {1'b0, lsa}) begin aeg <= 2'd1; n_decay1 <= 1'b1; end
                if (a >= lea_e) begin
                    if ({1'b0, lsa} > lea_e) begin if (a >= {1'b0, lsa}) begin n_looped <= 1'b1; a = 17'd0; dis = 1'b1; end end
                    else begin n_looped <= 1'b1; if (!lpctl) begin a = 17'd0; dis = 1'b1; end else a = {1'b0, lsa}; end
                end
                if (dis) begin n_disable <= 1'b1; aeg <= RELEASE; end
                n_ca <= a; c <= a;
                last <= n == 11'd1;
                n <= n - 11'd1;
                st <= T_DEC;
            end
            T_DEC: begin            // what this position needs from memory
                second <= 1'b0;
                nx <= ((c + 17'd1) >= lea_e && lea_e > {1'b0, lsa}) ? {1'b0, lsa} : c + 17'd1;   // the next position
                if (fmt == NOISE) begin     // two steps of the generator, a clock each (no game uses it)
                    if (last) begin
                        logic [31:0] a1;
                        a1 = n_noise * 32'h41C64E6D + 32'h3039;
                        n_noise <= a1; n_s0 <= a1[31:16];
                        st <= T_NZ;
                    end else st <= (n == 11'd0) ? T_DONE : T_STEP;
                end else if ((fmt == PCM16 || fmt == PCM8) && !last) st <= T_STEP;
                else begin
                    // ADPCM: the predictor at this position (saved at the loop start, or restored there in mode 2)
                    q <= n_quant; prev <= n_s0;
                    if (fmt == ADPCM || fmt == ADPCM_LONG) begin
                        if (c == {1'b0, lsa}) begin
                            if (!n_in_loop) begin n_in_loop <= 1'b1; n_ls_quant <= n_quant; n_ls_prev <= n_s0; end
                            else if (fmt == ADPCM) begin q <= n_ls_quant; prev <= n_ls_prev; end
                        end
                    end
                    rd_req <= 1'b1;
                    rd_byte <= fmt != PCM16;
                    rd_addr <= ra;
                    st <= T_RD0;
                end
            end
            T_RD0: if (rd_ack) begin    // the sample at c (s0), or at nx (s1)
                rd_req <= 1'b0;
                if (fmt == PCM16) begin
                    if (!second) n_s0 <= rd_data; else n_s1 <= rd_data;
                end else if (fmt == PCM8) begin
                    if (!second) n_s0 <= {rd_data[7:0], 8'd0}; else n_s1 <= {rd_data[7:0], 8'd0};
                end else begin
                    logic [16:0] at;
                    at = second ? nx : c;
                    nb4_d <= at[0] ? rd_data[7:4] : rd_data[3:0]; sd <= 1'b1;      // the sample: next clock (above)
                    if (!second) begin
                        nb_d <= at[0] ? rd_data[6:4] : rd_data[2:0]; qd <= 1'b1;   // the step: next clock (above)
                    end
                    if (!second && !last) n_s1 <= 16'sd0;
                end
                st <= T_RD1;
            end
            T_RD1: begin                // the second sample, at the last position
                if (sd) begin           // the sample read in T_RD0, from q and prev as they were then (for s1: chosen
                    logic signed [15:0] r;  // when its read went out, in the T_RD1 before)
                    r = dec_s(nb4_d, prev, q, dq1, dq3);
                    if (!second) begin n_s0 <= r; prev <= r; end
                    else n_s1 <= r;
                    sd <= 1'b0;
                end
                if (qd) begin
                    logic [30:0] rq;
                    rq = dec({1'b0, nb_d}, 16'sd0, q);
                    q <= rq[30:16]; n_quant <= rq[30:16]; qd <= 1'b0;
                end
                if (last && !second) begin
                    second <= 1'b1;
                    // mode 2 looks ahead across the loop with the predictor saved at the loop start
                    if (fmt == ADPCM && nx == {1'b0, lsa} && n_in_loop) begin q <= n_ls_quant; prev <= n_ls_prev; end
                    rd_req <= 1'b1;
                    rd_addr <= ra;
                    st <= T_RD0;
                end else st <= (n == 11'd0) ? T_DONE : T_STEP;
            end
            T_NZ: begin
                logic [31:0] a2;
                a2 = n_noise * 32'h41C64E6D + 32'h3039;
                n_noise <= a2; n_s1 <= a2[31:16];
                st <= (n == 11'd0) ? T_DONE : T_STEP;
            end
            default: begin done <= 1'b1; st <= T_IDLE; end
        endcase
    end
    // synthesis translate_off
    // the sums made ahead are q's in every decode, and the decode from them is dec's sample
    always_ff @(posedge clk) begin
        if (!rst && st == T_RD1 && sd &&
            (dq1 !== 19'(q >> 3) + 19'(q >> 2) || dq3 !== 19'(q >> 1) + 19'(q) ||
             dec_s(nb4_d, prev, q, dq1, dq3) !== 16'(dec(nb4_d, prev, q))))
            $fatal(1, "aica_vstep: the sample's decode from the sums made ahead differs from dec's");
    end
    // synthesis translate_on
endmodule
`default_nettype wire
