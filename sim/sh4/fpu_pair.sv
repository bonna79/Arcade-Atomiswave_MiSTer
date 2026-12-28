`default_nettype none
// fpu_pair.sv: the FPU bench's top (tb_fpu.cpp, run_fpu.sh): sh4_fpu as int_pipe.sv uses it, the main unit and the
// divider (DIVU: FDIV, FSQRT, FSRRA), each operation to its own, with sh4_fpu's ports.
module fpu_pair (
	input  logic        clk,
	input  logic        rst,
	input  logic        start,
	input  logic        go,
	input  logic        cancel,
	input  logic [3:0]  op,
	input  logic [31:0] a, b, c, i,
	input  logic [127:0] fvn, fvm,
	input  logic [511:0] xmtrx,
	output logic        busy,
	output logic        done,
	output logic [31:0] res,
	output logic [127:0] res4,
	output logic        t
);
	wire        d = op == 4'd3 || op == 4'd4 || op == 4'd10;
	logic       m_busy, m_done, d_busy, d_done;
	logic [31:0] m_res, d_res;
	sh4_fpu #(.DIVU(1'b0)) u_m (.clk(clk), .rst(rst), .start(start && !d), .go(go && !d), .cancel(cancel), .op(op), .op_vec(op == 4'd11 || op == 4'd12), .op_tr(op == 4'd12), .byp_a(1'b0), .byp_b(1'b0), .byp_c(1'b0),
		.a(a), .b(b), .c(c), .i(i), .fvn(fvn), .fvm(fvm), .xmtrx(xmtrx), .busy(m_busy), .done(m_done), .res(m_res),
		.res4(res4), .t(t));
	sh4_fpu #(.DIVU(1'b1)) u_d (.clk(clk), .rst(rst), .start(start && d), .go(go && d), .cancel(cancel), .op(op), .op_vec(op == 4'd11 || op == 4'd12), .op_tr(op == 4'd12), .byp_a(1'b0), .byp_b(1'b0), .byp_c(1'b0),
		.a(a), .b(b), .c(c), .i(i), .fvn(fvn), .fvm(fvm), .xmtrx(xmtrx), .busy(d_busy), .done(d_done), .res(d_res),
		.res4(), .t());
	assign busy = m_busy || d_busy;
	assign done = m_done || d_done;
	assign res  = d_done ? d_res : m_res;
endmodule
`default_nettype wire
