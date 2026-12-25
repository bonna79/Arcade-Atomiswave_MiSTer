`default_nettype none

/*
    SH-4 port: the CPU as the system sees it (atomiswave-mister) - HS3's cpu_core with the SH-4's caches
    (sh4_cache.sv) and the SH7091's on-chip peripherals (sh4_periph.sv).

    The cache is the core's one bus master and keeps one transaction outstanding (it waits for each response), so the
    router is a remembered choice: P4 addresses (bits 31:29 = 111; the cache passes on only the peripheral registers)
    go to sh4_periph, single reads of area 6 (FSCA's sine table) to sh4_fsca, everything else - areas 0-7 through
    P0-P3 - out on I_BUS; the response comes back from where the request went. Holly's interrupt level comes in on i_IRL, through the peripherals' INTC; no NMI.
*/

module sh4_cpu #(
    parameter [31:0] RESET_PC   = 32'hA000_0000,
    parameter        BIG_ENDIAN = 1'b0               //the Atomiswave runs the SH-4 little endian
) (
    input   wire            i_RST_n,
    input   wire            i_CLK,
    input   wire            i_CEN,

    IBus_1.master           I_BUS,              //memory and the system's registers (everything but P4)

    input   wire            i_PCLK_TICK,        //one Pphi clock (50 MHz on the board): the timer's
    input   wire    [3:0]   i_IRL,              //Holly's interrupt level, encoded (15 = none)

    output  wire    [31:0]  o_DMAC_SAR2,        //DMAC channel 2, for the system's DMA engine
    output  wire    [31:0]  o_DMAC_DMATCR2,
    output  wire    [31:0]  o_DMAC_CHCR2,
    output  wire    [31:0]  o_DMAC_DMAOR,
    input   wire            i_CH2_DONE,
    input   wire    [31:0]  i_CH2_LEN,

    input   wire    [15:0]  i_PDTRA_IN,         //port A (the board's serial ID chip)
    output  wire    [15:0]  o_PDTRA,
    output  wire    [31:0]  o_PCTRA,

    output  wire            o_SCIF_TX_VALID,    //debug text the game prints
    output  wire    [7:0]   o_SCIF_TX_DATA,

    output  wire            dbg_o_RETIRE_VALID,
    output  wire    [31:0]  dbg_o_RETIRE_PC,
    output  wire            dbg_o_EXC_VALID,
    output  wire    [2:0]   dbg_o_EXC_CAUSE,
    output  wire    [31:0]  dbg_o_EXC_PC,
    output  wire    [31:0]  dbg_o_EXPEVT,
    output  wire    [31:0]  dbg_o_EXC_ACCESS_ADDR,
    output  wire    [2:0]   dbg_o_FILL      //pulses: an instruction fill, an operand fill, a line written out
);

IBus_1          CORE_BUS();
IBus_1          PER_BUS();

//The interrupt request is registered between the peripherals and the core: priorities, IRL and the timers' flags
//through the level compare into the fetch side was the slowest path in the device. A request is seen, and gone, a
//clock later; level and code move together.
wire            int_valid_p;
wire    [3:0]   int_level_p;
wire    [11:0]  int_code_p;
logic           int_valid;
logic   [3:0]   int_level;
logic   [11:0]  int_code;
//A write to Holly's interrupt registers (SB_IST*, SB_IML*: 005F69xx) is posted, and the level it lowers comes back through
//the bridge 13-14 clocks after the bus took the write (at 120 MHz): a handler that clears its flag and returns at once
//would enter again for nothing. No request goes to the core until the level has had time to fall (2026-12-25).
logic           hint_wr;
logic   [4:0]   hint_hold;
always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        hint_wr   <= 1'b0;
        hint_hold <= 5'd0;
    end
    else begin
        hint_wr <= CORE_BUS.req_valid && CORE_BUS.req_write && !CORE_BUS.req_burst && CORE_BUS.req_addr[31:29] != 3'b111 &&
                   CORE_BUS.req_addr[28:8] == 21'h05F69;
        if(hint_wr)                hint_hold <= 5'd31;
        else if(hint_hold != 5'd0) hint_hold <= hint_hold - 5'd1;
    end
end
always_ff @(posedge i_CLK) begin
    int_valid <= int_valid_p && !hint_wr && hint_hold == 5'd0;
    int_level <= int_level_p;
    int_code  <= int_code_p;
end

cpu_core #(
    .RESET_PC               (RESET_PC                               ),
    .BIG_ENDIAN             (BIG_ENDIAN                             ),
    .SH4                    (1'b1                                   )
) u_core (
    .i_POR_n                (i_RST_n                                ),
    .i_RST_n                (i_RST_n                                ),
    .i_CLK                  (i_CLK                                  ),
    .i_CEN                  (i_CEN                                  ),
    .I_BUS                  (CORE_BUS                               ),
    .o_MON_VLD              (                                       ),
    .o_MON_CGEN             (dbg_o_FILL[0]                          ),
    .o_MON_CSDR             (dbg_o_FILL[1]                          ),
    .o_MON_WR               (dbg_o_FILL[2]                          ),
    .o_MON_BST              (                                       ),
    .i_MON_A2SDR            (1'b0                                   ),
    .i_MON_A3SDR            (1'b0                                   ),
    .i_NMI_VALID            (1'b0                                   ),
    .i_NMI_BLMSK            (1'b0                                   ),
    .i_INT_VALID            (int_valid                              ),
    .i_INT_LEVEL            (int_level                              ),
    .i_INT_CODE             (int_code                               ),
    .o_INT_ACK              (                                       ),
    .o_NMI_ACK              (                                       ),
    .dbg_o_RETIRE_VALID     (dbg_o_RETIRE_VALID                     ),
    .dbg_o_RETIRE_PC        (dbg_o_RETIRE_PC                        ),
    .dbg_o_RETIRE_INST      (                                       ),
    .dbg_o_RETIRE_GPR_WE    (                                       ),
    .dbg_o_RETIRE_GPR       (                                       ),
    .dbg_o_RETIRE_GPR_DATA  (                                       ),
    .dbg_o_RETIRE_GPR1_WE   (                                       ),
    .dbg_o_RETIRE_GPR1      (                                       ),
    .dbg_o_RETIRE_GPR1_DATA (                                       ),
    .dbg_o_RETIRE_PART      (                                       ),
    .dbg_i_HOLD_D           (1'b0                                   ),
    .dbg_o_DREQ             (                                       ),
    .dbg_o_DADDR            (                                       ),
    .dbg_o_DACC             (                                       ),
    .dbg_o_DACC_ADDR        (                                       ),
    .dbg_o_FPUL             (                                       ),
    .dbg_o_FPSCR            (                                       ),
    .dbg_o_FPR              (                                       ),
    .dbg_o_FETCH_PC         (                                       ),
    .dbg_o_SR               (                                       ),
    .dbg_o_GBR              (                                       ),
    .dbg_o_SSR              (                                       ),
    .dbg_o_SPC              (                                       ),
    .dbg_o_VBR              (                                       ),
    .dbg_o_MACH             (                                       ),
    .dbg_o_MACL             (                                       ),
    .dbg_o_PR               (                                       ),
    .dbg_o_TRA              (                                       ),
    .dbg_o_EXPEVT           (dbg_o_EXPEVT                           ),
    .dbg_o_INTEVT           (                                       ),
    .dbg_o_TEA              (                                       ),
    .dbg_o_EXC_VALID        (dbg_o_EXC_VALID                        ),
    .dbg_o_EXC_CAUSE        (dbg_o_EXC_CAUSE                        ),
    .dbg_o_EXC_PC           (dbg_o_EXC_PC                           ),
    .dbg_o_EXC_IN_DELAY_SLOT(                                       ),
    .dbg_o_EXC_ACCESS_WRITE (                                       ),
    .dbg_o_EXC_ACCESS_ADDR  (dbg_o_EXC_ACCESS_ADDR                  ),
    .dbg_o_TRAPA_VALID      (                                       ),
    .dbg_o_TRAPA_IMM        (                                       ),
    .dbg_o_RTE_VALID        (                                       ),
    .o_EXCEPTION_ENTRY_VALID(                                       ),
    .o_EXCEPTION_ENTRY_PC   (                                       ),
    .o_SLEEP_VALID          (                                       ),
    .o_LDTLB_VALID          (                                       )
);

sh4_periph u_periph (
    .i_RST_n                (i_RST_n                                ),
    .i_CLK                  (i_CLK                                  ),
    .i_CEN                  (i_CEN                                  ),
    .BUS                    (PER_BUS                                ),
    .i_PCLK_TICK            (i_PCLK_TICK                            ),
    .i_IRL                  (i_IRL                                  ),
    .o_INT_VALID            (int_valid_p                            ),
    .o_INT_LEVEL            (int_level_p                            ),
    .o_INT_CODE             (int_code_p                             ),
    .o_DMAC_SAR2            (o_DMAC_SAR2                            ),
    .o_DMAC_DMATCR2         (o_DMAC_DMATCR2                         ),
    .o_DMAC_CHCR2           (o_DMAC_CHCR2                           ),
    .o_DMAC_DMAOR           (o_DMAC_DMAOR                           ),
    .i_CH2_DONE             (i_CH2_DONE                             ),
    .i_CH2_LEN              (i_CH2_LEN                              ),
    .i_PDTRA_IN             (i_PDTRA_IN                             ),
    .o_PDTRA                (o_PDTRA                                ),
    .o_PCTRA                (o_PCTRA                                ),
    .o_SCIF_TX_VALID        (o_SCIF_TX_VALID                        ),
    .o_SCIF_TX_DATA         (o_SCIF_TX_DATA                         )
);

///////////////////////////////////////////////////////////
//////  The router
////

wire            sel_per = CORE_BUS.req_addr[31:29] == 3'b111;
wire            sel_fsc = !sel_per && CORE_BUS.req_addr[28:26] == 3'd6 && !CORE_BUS.req_write && !CORE_BUS.req_burst;
wire            sel_loc = sel_per || sel_fsc;
logic           to_per_q;           //the outstanding transaction went to the peripherals or to the sine table
logic           fsc_busy, fsc_valid;
logic   [31:0]  fsc_rdata;          

sh4_fsca u_fsca (
    .clk                    (i_CLK                                  ),
    .rst_n                  (i_RST_n                                ),
    .req                    (i_CEN && CORE_BUS.req_valid && sel_fsc && !fsc_busy),
    .i                      (CORE_BUS.req_addr[17:2]                ),
    .busy                   (fsc_busy                               ),
    .valid                  (fsc_valid                              ),
    .rdata                  (fsc_rdata                              ),
    .take                   (i_CEN && to_per_q && CORE_BUS.rsp_ready)
);

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) to_per_q <= 1'b0;
    else if(i_CEN && CORE_BUS.req_valid && CORE_BUS.req_ready) to_per_q <= sel_loc;
end

assign  PER_BUS.req_valid    = CORE_BUS.req_valid && sel_per;
assign  I_BUS.req_valid      = CORE_BUS.req_valid && !sel_loc;
assign  CORE_BUS.req_ready   = sel_loc ? (PER_BUS.req_ready && !fsc_busy) : I_BUS.req_ready;

assign  PER_BUS.req_write    = CORE_BUS.req_write;   assign  I_BUS.req_write    = CORE_BUS.req_write;
assign  PER_BUS.req_size     = CORE_BUS.req_size;    assign  I_BUS.req_size     = CORE_BUS.req_size;
assign  PER_BUS.req_burst    = CORE_BUS.req_burst;   assign  I_BUS.req_burst    = CORE_BUS.req_burst;
assign  PER_BUS.req_addr     = CORE_BUS.req_addr;    assign  I_BUS.req_addr     = CORE_BUS.req_addr;
assign  PER_BUS.req_wdata    = CORE_BUS.req_wdata;   assign  I_BUS.req_wdata    = CORE_BUS.req_wdata;
assign  PER_BUS.req_wstrb    = CORE_BUS.req_wstrb;   assign  I_BUS.req_wstrb    = CORE_BUS.req_wstrb;
assign  PER_BUS.req_lock     = CORE_BUS.req_lock;    assign  I_BUS.req_lock     = CORE_BUS.req_lock;
assign  PER_BUS.req_dack     = 1'b0;                 assign  I_BUS.req_dack     = CORE_BUS.req_dack;
assign  PER_BUS.req_dack_ch  = 1'b0;                 assign  I_BUS.req_dack_ch  = CORE_BUS.req_dack_ch;
assign  PER_BUS.req_saddr    = 1'b0;                 assign  I_BUS.req_saddr    = CORE_BUS.req_saddr;
assign  PER_BUS.req_pairs    = 1'b0;                 assign  I_BUS.req_pairs    = CORE_BUS.req_pairs;

assign  CORE_BUS.rsp_valid   = to_per_q ? (PER_BUS.rsp_valid || fsc_valid) : I_BUS.rsp_valid;
assign  CORE_BUS.rsp_rdata   = to_per_q ? (fsc_valid ? fsc_rdata : PER_BUS.rsp_rdata) : I_BUS.rsp_rdata;
assign  CORE_BUS.rsp_fault   = to_per_q ? PER_BUS.rsp_fault : I_BUS.rsp_fault;
assign  CORE_BUS.rsp_two     = !to_per_q && I_BUS.rsp_two;
assign  CORE_BUS.rsp_rdata2  = I_BUS.rsp_rdata2;
assign  PER_BUS.rsp_ready    = to_per_q && CORE_BUS.rsp_ready;
assign  I_BUS.rsp_ready      = !to_per_q && CORE_BUS.rsp_ready;

endmodule

`default_nettype none
