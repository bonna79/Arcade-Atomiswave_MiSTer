// aw2d_ooc.sv: aw2d_core alone in the FPGA, for its size and clock. Every input of the core comes from a shift
// register and every output goes into one, so the core keeps all its logic and its timing is register to register.
module aw2d_ooc (
    input  clk,
    input  rst_n,
    input  si,
    output so
);
    localparam NI = 301, NO = 108;
    reg           rst;
    reg  [NI-1:0] i;
    reg  [NO-1:0] o;
    wire [NO-1:0] q;
    always_ff @(posedge clk) begin
        rst <= !rst_n;
        i   <= {i[NI-2:0], si};
        o   <= q ^ {o[NO-2:0], o[NO-1]};
    end
    assign so = o[NO-1];

    aw2d_core u_core (
        .clk(clk), .rst(rst),
        .start(i[0]), .field(i[1]), .hdr_base(i[25:2]), .bg_argb(i[57:26]), .bg_depth(i[89:58]),
        .lm_ack(i[90]), .lm_valid(i[91]), .lm_data(i[155:92]),
        .pal_ctrl(i[157:156]), .pal_we(i[158]), .pal_waddr(i[168:159]), .pal_wdata(i[200:169]),
        .fog_we(i[268]), .fog_waddr(i[276:269]), .fog_wdata(i[300:277]),
        .tx_ack(i[201]), .tx_valid(i[202]), .tx_data(i[266:203]), .fb_ready(i[267]),
        .busy(q[0]), .lm_req(q[1]), .lm_addr(q[25:2]), .lm_len(q[33:26]),
        .tx_req(q[34]), .tx_addr(q[54:35]), .tx_beats(q[63:55]),
        .fb_valid(q[64]), .fb_x(q[74:65]), .fb_y(q[83:75]), .fb_rgb(q[107:84])
    );
endmodule
