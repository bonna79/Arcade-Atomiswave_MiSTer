// aica_vregs_ooc.sv: aica_vregs alone between registers: inputs from a shift register, outputs into one
module aica_vregs_ooc (input clk, input rst_n, input si, output so);
    localparam NI = 312, NO = 512;
    reg [NI-1:0] i; reg [NO-1:0] o; reg [NO-1:0] qr; wire [NO-1:0] q;
    logic [15:0] r [0:17];
    always_comb for (int k = 0; k < 18; k++) r[k] = i[16*k +: 16];
    logic [12:0] fl [0:4];
    always_ff @(posedge clk) begin i <= {i[NI-2:0], si}; qr <= q; o <= qr ^ {o[NO-2:0], o[NO-1]}; end
    assign so = o[NO-1];
    aica_vregs u (.r(r), .lfo_cnt(i[297:288]), .lfo_st(i[305:298]), .lfo_reload(i[306]), .lfo_step(i[307]),
        .n_lfo_cnt(q[9:0]), .n_lfo_st(q[17:10]), .alfo(q[25:18]), .plfo(q[36:26]), .fmt(q[39:37]), .sa(q[62:40]),
        .lsa(q[78:63]), .lea(q[94:79]), .lpctl(q[95]), .lpslnk(q[96]), .kyonb(q[97]), .voff(q[98]), .rate(q[116:99]),
        .aeg_state(i[309:308]), .aeg_rate(q[148:117]), .feg_state(i[311:310]), .feg_rate(q[180:149]), .decay2(q[190:181]),
        .feg_on(q[191]), .q(q[204:192]), .flv(fl), .att_l(q[214:205]), .att_r(q[224:215]),
        .att_d(q[234:225]), .isel(q[238:235]));
    assign q[303:239] = {fl[0], fl[1], fl[2], fl[3], fl[4]};
    assign q[511:304] = {i[207:0]};
endmodule
