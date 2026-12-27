// aw_bus_ooc.sv: aw_bus alone, as aw_sys.sv builds it with main RAM in DDR3 (no second-level cache of its own, AL 8),
// inputs from a shift register, outputs into one
module aw_bus_ooc (input clk, input rst_n, input si, output so);
    localparam NI = 173, NO = 347;
    reg rst; reg [NI-1:0] i; reg [NO-1:0] o; wire [NO-1:0] q;
    always_ff @(posedge clk) begin rst <= !rst_n; i <= {i[NI-2:0], si}; o <= q ^ {o[NO-2:0], o[NO-1]}; end
    assign so = o[NO-1];
    aw_bus #(.L2_EN(1'b0), .SDW(1'b0), .AL(8)) u (.clk(clk), .rst(rst),
        .q_valid(i[0]), .q_take(q[0]), .q_write(i[1]), .q_burst(i[2]), .q_size(i[4:3]), .q_addr(i[33:5]),
        .q_wdata(i[65:34]), .q_wstrb(i[69:66]), .a_push(q[1]), .a_slow(i[70]), .a_data(q[33:2]), .a_pair(q[34]),
        .a_data2(q[66:35]), .lmmode0(i[71]), .lmmode1(i[72]), .l2_inv(1'b0), .l2_inv_word(26'd0), .l2_dis(1'b1),
        .r_req(q[73:67]), .r_we(q[74]), .r_addr(q[103:75]), .r_wdata(q[135:104]), .r_be(q[139:136]), .r_ack(i[73]),
        .r_rdata(i[105:74]), .tw_valid(q[140]), .tw_ready(i[106]), .tw_data(q[172:141]), .tw_last(q[173]),
        .m_rd(q[174]), .m_we(q[175]), .m_addr(q[201:176]), .m_burst(q[209:202]), .m_wrap(q[210]), .m_wdata(q[274:211]),
        .m_be(q[282:275]), .m_busy(i[107]), .m_rvalid(i[108]), .m_rdata(i[172:109]), .dbg_unmapped(q[314:283]),
        .dbg_mem(q[346:315]));
endmodule
