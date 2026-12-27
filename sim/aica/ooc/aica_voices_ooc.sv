// aica_voices_ooc.sv: aica_voices alone (as aica_top connects it: mixs unused), inputs from a shift register, outputs
// into one
module aica_voices_ooc (input clk, input rst_n, input si, output so);
    localparam NI = 72, NO = 152;
    reg rst; reg [NI-1:0] i; reg [NO-1:0] o; wire [NO-1:0] q;
    always_ff @(posedge clk) begin rst <= !rst_n; i <= {i[NI-2:0], si}; o <= q ^ {o[NO-2:0], o[NO-1]}; end
    assign so = o[NO-1];
    wire signed [31:0] mixs [0:15];
    aica_voices u (.clk(clk), .rst(rst), .we(i[0]), .waddr(i[13:1]), .wbe(i[15:14]), .wdata(i[31:16]), .raddr(i[44:32]),
        .rdata(q[15:0]), .sample(i[45]), .dsp_on(1'b0), .done(q[16]), .mixl(q[48:17]), .mixr(q[80:49]), .mixs(mixs),
        .mslc(i[52:47]), .lp_clr(i[53]), .mon_eg(q[93:81]), .mon_sgc(q[95:94]), .mon_lp(q[96]), .mon_ca(q[112:97]),
        .rd_req(q[113]), .rd_addr(q[134:114]), .rd_byte(q[135]), .rd_ack(i[54]), .rd_data(i[70:55]));
    assign q[151:136] = {i[71], 15'd0};
endmodule
