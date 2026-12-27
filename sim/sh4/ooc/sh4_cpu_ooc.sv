// sh4_cpu_ooc.sv: the SH-4 port's whole CPU (rtl/sh4/sh4_cpu.sv: HS3's pipeline, the SH-4 caches, the FPU, the
// SH7091's peripherals) alone in the FPGA, for its size and clock. Every input comes from a shift register and every
// output it drives goes into one, so it keeps all its logic and its timing is register to register. The debug ports
// are left open, as the 2D core will leave them.
module sh4_cpu_ooc (
    input  clk,
    input  rst_n,
    input  si,
    output so
);
    localparam NI = 98, NO = 260;
    reg           rst_q;
    reg  [NI-1:0] i;
    reg  [NO-1:0] o;
    wire [NO-1:0] q;
    always_ff @(posedge clk) begin
        rst_q <= rst_n;
        i     <= {i[NI-2:0], si};
        o     <= q ^ {o[NO-2:0], o[NO-1]};
    end
    assign so = o[NO-1];

    IBus_1 BUS();
    assign BUS.req_ready = i[0];
    assign BUS.rsp_valid = i[1];
    assign BUS.rsp_rdata = i[33:2];
    assign BUS.rsp_fault = i[34];
    assign q[0]      = BUS.req_valid;
    assign q[1]      = BUS.req_write;
    assign q[3:2]    = BUS.req_size;
    assign q[4]      = BUS.req_burst;
    assign q[36:5]   = BUS.req_addr;
    assign q[68:37]  = BUS.req_wdata;
    assign q[72:69]  = BUS.req_wstrb;
    assign q[73]     = BUS.req_lock;
    assign q[74]     = BUS.rsp_ready;

    sh4_cpu #(.RESET_PC(32'hA000_0000), .BIG_ENDIAN(1'b0)) u_cpu (
        .i_RST_n(rst_q), .i_CLK(clk), .i_CEN(1'b1),
        .I_BUS(BUS),
        .i_PCLK_TICK(i[35]), .i_IRL(i[39:36]),
        .o_DMAC_SAR2(q[106:75]), .o_DMAC_DMATCR2(q[138:107]), .o_DMAC_CHCR2(q[170:139]), .o_DMAC_DMAOR(q[202:171]),
        .i_CH2_DONE(i[40]), .i_CH2_LEN(i[72:41]),
        .i_PDTRA_IN(i[88:73]), .o_PDTRA(q[218:203]), .o_PCTRA(q[250:219]),
        .o_SCIF_TX_VALID(q[251]), .o_SCIF_TX_DATA(q[259:252]),
        .i_SCIF_RX_VALID(i[89]), .i_SCIF_RX_DATA(i[97:90]),
        .dbg_o_RETIRE_VALID(), .dbg_o_RETIRE_PC(), .dbg_o_EXC_VALID(), .dbg_o_EXC_CAUSE(), .dbg_o_EXC_PC()
    );
endmodule
