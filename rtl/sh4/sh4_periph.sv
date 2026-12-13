`default_nettype none

/*
    SH-4 port: the SH7091's on-chip peripherals the ten games use, behind the cache's I bus (atomiswave-mister).
    sh4_cpu.sv routes every P4 access the cache passes on (address bits 31:29 = 111) here; what the cache keeps
    (CCR, QACR, MMUCR, the store queues, the arrays) and exc_handler keeps (TRA, EXPEVT, INTEVT, TEA) never arrives.

    What the games do with each block was measured (docs/system.md, work/sh4/regs.md), and that is what is here:
      BSC   written at boot; storage with Flycast's masks (bsc.cpp). RFCR reads 17, as Flycast holds it to help
            the boards boot. PDTRA reads i_PDTRA_IN: on the Atomiswave the board's serial ID chip answers
            there (Flycast's board ID read); what software writes goes out on o_PDTRA. SDMR2/3 writes are dropped.
      DMAC  channel 2 only, started from Holly's CH2 registers: SAR2, DMATCR2, CHCR2 and DMAOR go out to the system's
            DMA engine, which pulses i_CH2_DONE with the length moved: SAR2 advances by it (as on the chip; Flycast
            leaves it, and the games rewrite it before every transfer and never read it), DMATCR2 = 0, CHCR2.TE = 1.
            The other channels are storage. No DMAC interrupt.
      INTC  ICR and IPRA-C are storage. The interrupt out is the highest of Holly's IRL level (i_IRL, 15 = none;
            level 15 - IRL, INTEVT 0x200 + 0x20 * IRL) and the timer underflows (TUNI0-2, levels from IPRA,
            INTEVT 0x400 + 0x20 * n), IRL first on a tie. Only IRL levels 6 and 4 occur in the games.
      TMU   all three channels: TCNTn counts down at Pphi/4, /16, /64, /256 or /1024 (TCRn.TPSC) while TSTR.STRn is
            set, Pphi being one i_PCLK_TICK (50 MHz on the board; the system makes the tick from its own clock);
            below 0 it reloads TCORn and sets TCRn.UNF, which software clears by writing 0. The games read TCNT0 in
            busy-wait loops (11,500 times a vblank) and use no timer interrupt. Input capture is not modelled.
      SCI, SCIF  four games print debug text through SCIF: status always reads "transmit empty" (SCFSR2 TDFE and
            TEND, SCSSR1 TDRE and TEND), every SCFTDR2 write goes out on o_SCIF_TX_*; the FIFO counts read 0.
    Anything else reads 0 and ignores writes. One access at a time: a request is taken into registers, decoded the
    next clock and answered the clock after (2026-12-13: the decode of the cache's live request address was one of the
    paths that missed 115.7 MHz; the games read TCNT0 in busy-wait loops, so the clock more costs nothing).
*/

module sh4_periph (
    input   wire            i_RST_n,
    input   wire            i_CLK,
    input   wire            i_CEN,

    IBus_1.slave            BUS,

    input   wire            i_PCLK_TICK,        //one Pphi clock (50 MHz on the board)

    input   wire    [3:0]   i_IRL,              //Holly's interrupt level, encoded (15 = none)
    output  logic           o_INT_VALID,
    output  logic   [3:0]   o_INT_LEVEL,
    output  logic   [11:0]  o_INT_CODE,

    output  wire    [31:0]  o_DMAC_SAR2,        //DMAC channel 2, for the system's DMA engine
    output  wire    [31:0]  o_DMAC_DMATCR2,
    output  wire    [31:0]  o_DMAC_CHCR2,
    output  wire    [31:0]  o_DMAC_DMAOR,
    input   wire            i_CH2_DONE,         //the engine finished a channel-2 transfer
    input   wire    [31:0]  i_CH2_LEN,          //  of this many bytes

    input   wire    [15:0]  i_PDTRA_IN,         //port A as read (the board's serial ID chip)
    output  wire    [15:0]  o_PDTRA,            //port A as written
    output  wire    [31:0]  o_PCTRA,            //port A's control (directions, pull-ups)

    output  logic           o_SCIF_TX_VALID,    //a character written to SCFTDR2
    output  logic   [7:0]   o_SCIF_TX_DATA
);

wire            cen = i_CEN;

///////////////////////////////////////////////////////////
//////  Registers
////

//BSC (0xFF80_0000)
logic   [31:0]  bcr1, wcr1, wcr2, wcr3, mcr, pctra, pctrb;
logic   [15:0]  bcr2, pcr, rtcsr, rtcnt, rtcor, pdtra, pdtrb, gpioic;
//DMAC (0xFFA0_0000): four channels of SAR, DAR, DMATCR, CHCR, then DMAOR
logic   [31:0]  dsar [0:3];
logic   [31:0]  ddar [0:3];
logic   [31:0]  dtcr [0:3];
logic   [31:0]  dchcr[0:3];
logic   [31:0]  dmaor;
//INTC (0xFFD0_0000)
logic   [15:0]  icr, ipra, iprb, iprc;
//TMU (0xFFD8_0000)
logic   [7:0]   tocr, tstr;
logic   [31:0]  tcor [0:2];
logic   [31:0]  tcnt [0:2];
logic   [15:0]  tcr  [0:2];
//SCIF (0xFFE8_0000) and SCI (0xFFE0_0000)
logic   [15:0]  scsmr2, scscr2, scfsr2, scfcr2, scsptr2, sclsr2;
logic   [7:0]   scbrr2;
logic   [7:0]   scsmr1, scbrr1, scscr1, scssr1, scscmr1, scsptr1;

assign  o_DMAC_SAR2    = dsar[2];
assign  o_DMAC_DMATCR2 = dtcr[2];
assign  o_DMAC_CHCR2   = dchcr[2];
assign  o_DMAC_DMAOR   = dmaor;
assign  o_PDTRA        = pdtra;
assign  o_PCTRA        = pctra;

///////////////////////////////////////////////////////////
//////  The bus: accept when idle, decode the registered request the next clock, answer the clock after
////

logic           busy;           //a response is up
logic   [31:0]  rsp_q;
logic           req_q;          //a request taken, decoded this clock
logic           req_wr_q;
logic   [31:0]  req_a_q, req_wd_q;
logic   [3:0]   req_ws_q;
assign  BUS.req_ready  = !busy && !req_q;
assign  BUS.rsp_valid  = busy;
assign  BUS.rsp_rdata  = rsp_q;
assign  BUS.rsp_fault  = 1'b0;

wire            acc  = BUS.req_valid && !busy && !req_q;
wire            wr   = req_q && req_wr_q;
wire    [31:0]  a    = req_a_q;
wire    [31:0]  wd   = req_wd_q;
wire    [3:0]   ws   = req_ws_q;
wire    [31:0]  bm   = {{8{ws[3]}}, {8{ws[2]}}, {8{ws[1]}}, {8{ws[0]}}};
//a masked, strobed write of a register: the bits outside mask (or outside the strobes) keep their value
function automatic logic [31:0] upd(input logic [31:0] old, input logic [31:0] mask);
    upd = (old & ~(mask & bm)) | (wd & mask & bm);
endfunction

//register reads (as the chip shows them)
logic   [31:0]  rd;
always_comb begin
    rd = 32'd0;
    case(a)
        32'hFF80_0000: rd = bcr1;
        32'hFF80_0004: rd = {16'd0, bcr2};
        32'hFF80_0008: rd = wcr1;
        32'hFF80_000C: rd = wcr2;
        32'hFF80_0010: rd = wcr3;
        32'hFF80_0014: rd = mcr;
        32'hFF80_0018: rd = {16'd0, pcr};
        32'hFF80_001C: rd = {16'd0, rtcsr};
        32'hFF80_0020: rd = {16'd0, rtcnt};
        32'hFF80_0024: rd = {16'd0, rtcor};
        32'hFF80_0028: rd = 32'd17;                     //RFCR, as Flycast holds it
        32'hFF80_002C: rd = pctra;
        32'hFF80_0030: rd = {16'd0, i_PDTRA_IN};
        32'hFF80_0040: rd = pctrb;
        32'hFF80_0044: rd = {16'd0, pdtrb};
        32'hFF80_0048: rd = {16'd0, gpioic};
        32'hFFA0_0040: rd = dmaor;
        32'hFFD0_0000: rd = {16'd0, icr};
        32'hFFD0_0004: rd = {16'd0, ipra};
        32'hFFD0_0008: rd = {16'd0, iprb};
        32'hFFD0_000C: rd = {16'd0, iprc};
        32'hFFD8_0000: rd = {24'd0, tocr};
        32'hFFD8_0004: rd = {24'd0, tstr};
        32'hFFE8_0000: rd = {16'd0, scsmr2};
        32'hFFE8_0004: rd = {24'd0, scbrr2};
        32'hFFE8_0008: rd = {16'd0, scscr2};
        32'hFFE8_0010: rd = {16'd0, scfsr2 | 16'h0060};  //TEND, TDFE: always room to send
        32'hFFE8_0018: rd = {16'd0, scfcr2};
        32'hFFE8_0020: rd = {16'd0, scsptr2};
        32'hFFE8_0024: rd = {16'd0, sclsr2};
        32'hFFE0_0000: rd = {24'd0, scsmr1};
        32'hFFE0_0004: rd = {24'd0, scbrr1};
        32'hFFE0_0008: rd = {24'd0, scscr1};
        32'hFFE0_0010: rd = {24'd0, scssr1 | 8'h84};    //TDRE, TEND
        32'hFFE0_0018: rd = {24'd0, scscmr1};
        32'hFFE0_001C: rd = {24'd0, scsptr1};
        default: begin
            if(a[31:8] == 24'hFFA000 && a[7:0] < 8'h40)        //DMAC channels: 0x10 apart
                case(a[3:2])
                    2'd0: rd = dsar [a[5:4]];
                    2'd1: rd = ddar [a[5:4]];
                    2'd2: rd = dtcr [a[5:4]];
                    2'd3: rd = dchcr[a[5:4]];
                endcase
            else if(a >= 32'hFFD8_0008 && a < 32'hFFD8_002C)    //TMU channels: 12 bytes apart
                for(int n = 0; n < 3; n++) begin
                    if(a == 32'hFFD8_0008 + 12 * n) rd = tcor[n];
                    if(a == 32'hFFD8_000C + 12 * n) rd = tcnt[n];
                    if(a == 32'hFFD8_0010 + 12 * n) rd = {16'd0, tcr[n]};
                end
        end
    endcase
end

///////////////////////////////////////////////////////////
//////  The timer's clock: one prescaler for the three channels
////

logic   [9:0]   presc;          //counts Pphi clocks
function automatic logic tmu_edge(input logic [2:0] tpsc, input logic [9:0] p);
    case(tpsc)
        3'd0:    tmu_edge = p[1:0] == 2'b11;            //Pphi/4
        3'd1:    tmu_edge = p[3:0] == 4'hF;             //Pphi/16
        3'd2:    tmu_edge = p[5:0] == 6'h3F;            //Pphi/64
        3'd3:    tmu_edge = p[7:0] == 8'hFF;            //Pphi/256
        3'd4:    tmu_edge = p[9:0] == 10'h3FF;          //Pphi/1024
        default: tmu_edge = 1'b0;                       //RTC clock or external: not here
    endcase
endfunction

///////////////////////////////////////////////////////////
//////  Writes, counting, completion
////

always_ff @(posedge i_CLK or negedge i_RST_n) begin
    if(!i_RST_n) begin
        busy <= 1'b0; rsp_q <= 32'd0;
        req_q <= 1'b0; req_wr_q <= 1'b0; req_a_q <= 32'd0; req_wd_q <= 32'd0; req_ws_q <= 4'd0;
        bcr1 <= 32'd0; bcr2 <= 16'h3FFC; wcr1 <= 32'h7777_7777; wcr2 <= 32'hFFFE_EFFF; wcr3 <= 32'h0777_7777;
        mcr <= 32'd0; pcr <= 16'd0; rtcsr <= 16'd0; rtcnt <= 16'd0; rtcor <= 16'd0;
        pctra <= 32'd0; pdtra <= 16'd0; pctrb <= 32'd0; pdtrb <= 16'd0; gpioic <= 16'd0;
        for(int c = 0; c < 4; c++) begin dsar[c] <= 32'd0; ddar[c] <= 32'd0; dtcr[c] <= 32'd0; dchcr[c] <= 32'd0; end
        dmaor <= 32'd0;
        icr <= 16'd0; ipra <= 16'd0; iprb <= 16'd0; iprc <= 16'd0;
        tocr <= 8'd0; tstr <= 8'd0;
        for(int n = 0; n < 3; n++) begin tcor[n] <= 32'hFFFF_FFFF; tcnt[n] <= 32'hFFFF_FFFF; tcr[n] <= 16'd0; end
        scsmr2 <= 16'd0; scbrr2 <= 8'hFF; scscr2 <= 16'd0; scfsr2 <= 16'h0060; scfcr2 <= 16'd0; scsptr2 <= 16'd0;
        sclsr2 <= 16'd0;
        scsmr1 <= 8'd0; scbrr1 <= 8'hFF; scscr1 <= 8'd0; scssr1 <= 8'h84; scscmr1 <= 8'd0; scsptr1 <= 8'd0;
        presc <= 10'd0;
        o_SCIF_TX_VALID <= 1'b0; o_SCIF_TX_DATA <= 8'd0;
    end
    else if(cen) begin
        //the bus
        if(busy && BUS.rsp_ready) busy <= 1'b0;
        if(acc) begin
            req_q    <= 1'b1;
            req_wr_q <= BUS.req_write;
            req_a_q  <= {BUS.req_addr[31:2], 2'b00};
            req_wd_q <= BUS.req_wdata;
            req_ws_q <= BUS.req_wstrb;
        end
        if(req_q) begin
            req_q <= 1'b0;
            busy  <= 1'b1;
            rsp_q <= req_wr_q ? 32'd0 : rd;
        end
        o_SCIF_TX_VALID <= 1'b0;

        //the timer: the prescaler, then each running channel on its edge
        if(i_PCLK_TICK) presc <= presc + 10'd1;
        for(int n = 0; n < 3; n++)
            if(i_PCLK_TICK && tstr[n] && tmu_edge(tcr[n][2:0], presc)) begin
                if(tcnt[n] == 32'd0) begin
                    tcnt[n]   <= tcor[n];
                    tcr[n][8] <= 1'b1;                          //UNF
                end
                else tcnt[n] <= tcnt[n] - 32'd1;
            end

        //the system's channel-2 engine finished
        if(i_CH2_DONE) begin
            dsar[2]     <= dsar[2] + i_CH2_LEN;
            dtcr[2]     <= 32'd0;
            dchcr[2][1] <= 1'b1;                                //TE
        end

        //software writes (after the above: a write wins its clock)
        if(wr) begin
            case(a)
                32'hFF80_0000: bcr1  <= upd(bcr1, 32'h033E_FFFD);
                32'hFF80_0004: bcr2  <= upd({16'd0, bcr2}, 32'h0000_3FFD);
                32'hFF80_0008: wcr1  <= upd(wcr1, 32'h7777_7777);
                32'hFF80_000C: wcr2  <= upd(wcr2, 32'hFFFE_EFFF);
                32'hFF80_0010: wcr3  <= upd(wcr3, 32'h0777_7777);
                32'hFF80_0014: mcr   <= upd(mcr, 32'hF8BB_FFFF);
                32'hFF80_0018: pcr   <= upd({16'd0, pcr}, 32'h0000_FFFF);
                32'hFF80_001C: rtcsr <= upd({16'd0, rtcsr}, 32'h0000_00FF);
                32'hFF80_0020: rtcnt <= upd({16'd0, rtcnt}, 32'h0000_00FF);
                32'hFF80_0024: rtcor <= upd({16'd0, rtcor}, 32'h0000_00FF);
                32'hFF80_002C: pctra <= upd(pctra, 32'hFFFF_FFFF);
                32'hFF80_0030: pdtra <= upd({16'd0, pdtra}, 32'h0000_FFFF);
                32'hFF80_0040: pctrb <= upd(pctrb, 32'h0000_00FF);
                32'hFF80_0044: pdtrb <= upd({16'd0, pdtrb}, 32'h0000_000F);
                32'hFF80_0048: gpioic <= upd({16'd0, gpioic}, 32'h0000_FFFF);
                32'hFFA0_0040: dmaor <= upd(dmaor, 32'h0000_8307);
                32'hFFD0_0000: icr   <= upd({16'd0, icr}, 32'h0000_4380);
                32'hFFD0_0004: ipra  <= upd({16'd0, ipra}, 32'h0000_FFFF);
                32'hFFD0_0008: iprb  <= upd({16'd0, iprb}, 32'h0000_FFFF);
                32'hFFD0_000C: iprc  <= upd({16'd0, iprc}, 32'h0000_FFFF);
                32'hFFD8_0000: tocr  <= upd({24'd0, tocr}, 32'h0000_0001);
                32'hFFD8_0004: tstr  <= upd({24'd0, tstr}, 32'h0000_0007);
                32'hFFE8_0000: scsmr2 <= upd({16'd0, scsmr2}, 32'h0000_007B);
                32'hFFE8_0004: scbrr2 <= upd({24'd0, scbrr2}, 32'h0000_00FF);
                32'hFFE8_0008: scscr2 <= upd({16'd0, scscr2}, 32'h0000_00FA);
                32'hFFE8_000C: if(ws[0]) begin
                    o_SCIF_TX_VALID <= 1'b1;
                    o_SCIF_TX_DATA  <= wd[7:0];
                end
                //SCFSR2: a status bit is cleared by writing 0 to it; TDFE and TEND read 1 anyway
                32'hFFE8_0010: if(ws[0]) scfsr2 <= scfsr2 & {8'hFF, wd[7:0]};
                32'hFFE8_0018: scfcr2 <= upd({16'd0, scfcr2}, 32'h0000_07FF);
                32'hFFE8_0020: scsptr2 <= upd({16'd0, scsptr2}, 32'h0000_00F3);
                32'hFFE8_0024: sclsr2 <= upd({16'd0, sclsr2}, 32'h0000_0001);
                32'hFFE0_0000: scsmr1 <= upd({24'd0, scsmr1}, 32'h0000_00FF);
                32'hFFE0_0004: scbrr1 <= upd({24'd0, scbrr1}, 32'h0000_00FF);
                32'hFFE0_0008: scscr1 <= upd({24'd0, scscr1}, 32'h0000_00FF);
                32'hFFE0_0010: if(ws[0]) scssr1 <= scssr1 & wd[7:0];
                32'hFFE0_0018: scscmr1 <= upd({24'd0, scscmr1}, 32'h0000_000F);
                32'hFFE0_001C: scsptr1 <= upd({24'd0, scsptr1}, 32'h0000_008F);
                default: begin
                    if(a[31:8] == 24'hFFA000 && a[7:0] < 8'h40)
                        case(a[3:2])
                            2'd0: dsar [a[5:4]] <= upd(dsar [a[5:4]], 32'hFFFF_FFFF);
                            2'd1: ddar [a[5:4]] <= upd(ddar [a[5:4]], 32'hFFFF_FFFF);
                            2'd2: dtcr [a[5:4]] <= upd(dtcr [a[5:4]], 32'h00FF_FFFF);
                            2'd3: dchcr[a[5:4]] <= upd(dchcr[a[5:4]], a[5] ? 32'hFF0A_FFF7 : 32'hFF0F_FFF7);
                        endcase
                    else
                        for(int n = 0; n < 3; n++) begin
                            if(a == 32'hFFD8_0008 + 12 * n) tcor[n] <= upd(tcor[n], 32'hFFFF_FFFF);
                            if(a == 32'hFFD8_000C + 12 * n) tcnt[n] <= upd(tcnt[n], 32'hFFFF_FFFF);
                            //TCR: UNF (bit 8) and ICPF (bit 9) only clear by writing 0
                            if(a == 32'hFFD8_0010 + 12 * n)
                                tcr[n] <= (upd({16'd0, tcr[n]}, 32'h0000_00FF) & ~32'h300) |
                                          ({16'd0, tcr[n]} & 32'h300 & (ws[1] ? wd : 32'hFFFF_FFFF));
                        end
                end
            endcase
        end
    end
end

///////////////////////////////////////////////////////////
//////  Interrupt arbitration
////

always_comb begin
    logic [3:0]  lvl;
    logic [11:0] code;
    lvl  = (i_IRL == 4'hF) ? 4'd0 : ~i_IRL;                 //IRL: level 15 - IRL
    code = 12'h200 | {3'd0, i_IRL, 5'd0};
    for(int n = 0; n < 3; n++) begin
        logic [3:0] p;
        p = ipra[15 - 4 * n -: 4];
        if(tcr[n][8] && tcr[n][5] && p > lvl) begin         //UNF with UNIE: TUNIn
            lvl  = p;
            code = 12'h400 | (12'(n) << 5);
        end
    end
    o_INT_VALID = lvl != 4'd0;
    o_INT_LEVEL = lvl;
    o_INT_CODE  = code;
end

endmodule

`default_nettype none
