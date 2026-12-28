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
            level 15 - IRL, INTEVT 0x200 + 0x20 * IRL), the timer underflows (TUNI0-2, levels from IPRA,
            INTEVT 0x400 + 0x20 * n) and the SCIF's receive (RXI, level from IPRC bits 7:4, INTEVT 0x720), in that
            order on a tie. Only IRL levels 6 and 4 occur in the games, and RXI only in Victory Furlong.
      TMU   all three channels: TCNTn counts down at Pphi/4, /16, /64, /256 or /1024 (TCRn.TPSC) while TSTR.STRn is
            set, Pphi being one i_PCLK_TICK (50 MHz on the board; the system makes the tick from its own clock);
            below 0 it reloads TCORn and sets TCRn.UNF, which software clears by writing 0. The games read TCNT0 in
            busy-wait loops (11,500 times a vblank) and use no timer interrupt. Input capture is not modelled.
      SCI, SCIF  four games print debug text through SCIF: status always reads "transmit empty" (SCFSR2 TDFE and
            TEND, SCSSR1 TDRE and TEND), every SCFTDR2 write goes out on o_SCIF_TX_*. Received characters
            (i_SCIF_RX_*: Victory Furlong's touch panel, aw_touch.sv) go into a 16-byte FIFO, as Flycast's
            serial.cpp: refused while SCSCR2.RE is 0 or SCFCR2.RFRST 1 (which empties it) or when it is full;
            SCFRDR2 reads and takes the oldest, SCFDR2 reads the count, SCFSR2 reads RDF and DR while it holds
            any, and RXI is requested meanwhile if SCSCR2.RIE is set. No receive errors.
    Anything else reads 0 and ignores writes. One access at a time: a request is taken into registers, done the next clock and answered the one after.

    Room (2026-12-09): the registers that are storage only (BSC but for port A, DMAC channels 0, 1 and 3 and DAR2,
    ICR, IPRB, IPRC, TOCR, the SCIF's and SCI's but for their status) are words of one small RAM (st, 64 x 32, read
    in the clock of the access) instead of some 900 flip-flops and their read multiplexer. A word not written since
    reset reads its reset value (sv: the RAM itself is not reset).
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
    output  logic   [7:0]   o_SCIF_TX_DATA,
    input   wire            i_SCIF_RX_VALID,    //a character received (one a clock at most)
    input   wire    [7:0]   i_SCIF_RX_DATA
);

wire            cen = i_CEN;

///////////////////////////////////////////////////////////
//////  Registers
////

//the registers the logic uses, in flip-flops:
//BSC (0xFF80_0000): port A
logic   [31:0]  pctra;
logic   [15:0]  pdtra;
//DMAC (0xFFA0_0000): channel 2's SAR, DMATCR and CHCR, and DMAOR
logic   [31:0]  dsar2, dtcr2, dchcr2;
logic   [31:0]  dmaor;
//INTC (0xFFD0_0000)
logic   [15:0]  ipra;
//TMU (0xFFD8_0000)
logic   [7:0]   tstr;
logic   [31:0]  tcor [0:2];
logic   [31:0]  tcnt [0:2];
logic   [15:0]  tcr  [0:2];
//SCIF (0xFFE8_0000) and SCI (0xFFE0_0000): the status registers
logic   [15:0]  scfsr2;
logic   [7:0]   scssr1;
//the SCIF's receive FIFO, and the bits of IPRC, SCSCR2 and SCFCR2 (st words) it needs at once
//(registers, not an MLAB, 2026-12-20: the timing check has no path from an MLAB's write side; see sh4_cache.sv's sq)
(* ramstyle = "logic" *) logic [7:0] rxf [0:15];
logic   [3:0]   rx_wp, rx_rp;
logic   [4:0]   rx_n;
logic   [3:0]   ipr_scif;       //IPRC bits 7:4
logic           sc_rie, sc_re;  //SCSCR2 bits 6, 4
logic           sc_rfrst;       //SCFCR2 bit 1

//the storage-only registers: a word of st each. sidx: {it is one, its word}; smask: the bits a write changes
//(Flycast's masks); srst: its reset value
(* ramstyle = "MLAB, no_rw_check" *) logic [31:0] st [0:63];
logic   [63:0]  sv;             //the word was written since reset
function automatic logic [6:0] sidx(input logic [31:0] x);
    sidx = 7'd0;
    case(x[31:16])
        16'hFF80: if(x[15:7] == 9'd0)                       //BSC: words 0-18
            case(x[6:2])
                5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd16, 5'd17, 5'd18: sidx = {2'b10, x[6:2]};
                default: ;
            endcase
        16'hFFA0: if(x[15:6] == 10'd0 && !(x[5:4] == 2'd2 && x[3:2] != 2'd1))   //DMAC: words 32-47
            sidx = {3'b110, x[5:2]};
        16'hFFD0: case(x[15:0])
            16'h0000: sidx = {1'b1, 6'd20};                 //ICR
            16'h0008: sidx = {1'b1, 6'd21};                 //IPRB
            16'h000C: sidx = {1'b1, 6'd22};                 //IPRC
            default: ;
        endcase
        16'hFFD8: if(x[15:0] == 16'h0000) sidx = {1'b1, 6'd23};     //TOCR
        16'hFFE8: case(x[15:0])
            16'h0000: sidx = {1'b1, 6'd24};                 //SCSMR2
            16'h0004: sidx = {1'b1, 6'd25};                 //SCBRR2
            16'h0008: sidx = {1'b1, 6'd26};                 //SCSCR2
            16'h0018: sidx = {1'b1, 6'd27};                 //SCFCR2
            16'h0020: sidx = {1'b1, 6'd28};                 //SCSPTR2
            16'h0024: sidx = {1'b1, 6'd29};                 //SCLSR2
            default: ;
        endcase
        16'hFFE0: case(x[15:0])
            16'h0000: sidx = {1'b1, 6'd48};                 //SCSMR1
            16'h0004: sidx = {1'b1, 6'd49};                 //SCBRR1
            16'h0008: sidx = {1'b1, 6'd50};                 //SCSCR1
            16'h0018: sidx = {1'b1, 6'd51};                 //SCSCMR1
            16'h001C: sidx = {1'b1, 6'd52};                 //SCSPTR1
            default: ;
        endcase
        default: ;
    endcase
endfunction
function automatic logic [31:0] smask(input logic [5:0] i);
    case(i)
        6'd0:  smask = 32'h033E_FFFD;   //BCR1
        6'd1:  smask = 32'h0000_3FFD;   //BCR2
        6'd2:  smask = 32'h7777_7777;   //WCR1
        6'd3:  smask = 32'hFFFE_EFFF;   //WCR2
        6'd4:  smask = 32'h0777_7777;   //WCR3
        6'd5:  smask = 32'hF8BB_FFFF;   //MCR
        6'd6:  smask = 32'h0000_FFFF;   //PCR
        6'd7, 6'd8, 6'd9: smask = 32'h0000_00FF;    //RTCSR, RTCNT, RTCOR
        6'd16: smask = 32'h0000_00FF;   //PCTRB
        6'd17: smask = 32'h0000_000F;   //PDTRB
        6'd18: smask = 32'h0000_FFFF;   //GPIOIC
        6'd20: smask = 32'h0000_4380;   //ICR
        6'd21, 6'd22: smask = 32'h0000_FFFF;        //IPRB, IPRC
        6'd23: smask = 32'h0000_0001;   //TOCR
        6'd24: smask = 32'h0000_007B;   //SCSMR2
        6'd25: smask = 32'h0000_00FF;   //SCBRR2
        6'd26: smask = 32'h0000_00FA;   //SCSCR2
        6'd27: smask = 32'h0000_07FF;   //SCFCR2
        6'd28: smask = 32'h0000_00F3;   //SCSPTR2
        6'd29: smask = 32'h0000_0001;   //SCLSR2
        6'd48, 6'd49, 6'd50: smask = 32'h0000_00FF; //SCSMR1, SCBRR1, SCSCR1
        6'd51: smask = 32'h0000_000F;   //SCSCMR1
        6'd52: smask = 32'h0000_008F;   //SCSPTR1
        default: begin                  //DMAC: SAR, DAR, DMATCR, CHCR of channel i[3:2]
            smask = 32'hFFFF_FFFF;
            if(i[1:0] == 2'd2) smask = 32'h00FF_FFFF;
            if(i[1:0] == 2'd3) smask = i[3] ? 32'hFF0A_FFF7 : 32'hFF0F_FFF7;
        end
    endcase
endfunction
function automatic logic [31:0] srst(input logic [5:0] i);
    case(i)
        6'd1:    srst = 32'h0000_3FFC;  //BCR2
        6'd2:    srst = 32'h7777_7777;  //WCR1
        6'd3:    srst = 32'hFFFE_EFFF;  //WCR2
        6'd4:    srst = 32'h0777_7777;  //WCR3
        6'd25, 6'd49: srst = 32'h0000_00FF;         //SCBRR2, SCBRR1
        default: srst = 32'd0;
    endcase
endfunction

assign  o_DMAC_SAR2    = dsar2;
assign  o_DMAC_DMATCR2 = dtcr2;
assign  o_DMAC_CHCR2   = dchcr2;
assign  o_DMAC_DMAOR   = dmaor;
assign  o_PDTRA        = pdtra;
assign  o_PCTRA        = pctra;

///////////////////////////////////////////////////////////
//////  The bus: accept when idle, do it from registers the next clock, answer the one after
////

logic           busy;           //a response is up
logic   [31:0]  rsp_q;
//The request is registered (2026-12-23): straight from the cache's state machine it crossed the address decode, the
//register's read and its masked write into st in one clock, -3.5 to -4.9 ns at 115.7 MHz in every build.
logic           q_v, q_write;
logic   [31:0]  q_addr, q_wdata;
logic   [3:0]   q_wstrb;
assign  BUS.req_ready  = !busy && !q_v;
assign  BUS.rsp_valid  = busy;
assign  BUS.rsp_rdata  = rsp_q;
assign  BUS.rsp_fault  = 1'b0;

wire            wr   = q_v && q_write;
wire    [31:0]  a    = {q_addr[31:2], 2'b00};
wire    [31:0]  bm   = {{8{q_wstrb[3]}}, {8{q_wstrb[2]}}, {8{q_wstrb[1]}}, {8{q_wstrb[0]}}};
//a masked, strobed write of a register: the bits outside mask (or outside the strobes) keep their value
function automatic logic [31:0] upd(input logic [31:0] old, input logic [31:0] mask);
    upd = (old & ~(mask & bm)) | (q_wdata & mask & bm);
endfunction

//register reads (as the chip shows them)
logic   [6:0]   si;                             //sidx(a), decoded with the request (2026-12-28)
wire    [31:0]  sq = sv[si[5:0]] ? st[si[5:0]] : srst(si[5:0]);
logic   [31:0]  rd;
always_comb begin
    rd = 32'd0;
    if(si[6]) rd = sq;
    else case(a)
        32'hFF80_0028: rd = 32'd17;                     //RFCR, as Flycast holds it
        32'hFF80_002C: rd = pctra;
        32'hFF80_0030: rd = {16'd0, i_PDTRA_IN};
        32'hFFA0_0020: rd = dsar2;
        32'hFFA0_0028: rd = dtcr2;
        32'hFFA0_002C: rd = dchcr2;
        32'hFFA0_0040: rd = dmaor;
        32'hFFD0_0004: rd = {16'd0, ipra};
        32'hFFD8_0004: rd = {24'd0, tstr};
        32'hFFE8_0010: rd = {16'd0, scfsr2 | 16'h0060 | {14'd0, {2{rx_n != 5'd0}}}};  //TEND, TDFE: always room
                                                        //to send; RDF, DR: received characters wait
        32'hFFE8_0014: rd = {24'd0, rxf[rx_rp]};        //SCFRDR2
        32'hFFE8_001C: rd = {27'd0, rx_n};              //SCFDR2 (nothing waits to be sent)
        32'hFFE0_0010: rd = {24'd0, scssr1 | 8'h84};    //TDRE, TEND
        default:
            if(a >= 32'hFFD8_0008 && a < 32'hFFD8_002C)         //TMU channels: 12 bytes apart
                for(int n = 0; n < 3; n++) begin
                    if(a == 32'hFFD8_0008 + 12 * n) rd = tcor[n];
                    if(a == 32'hFFD8_000C + 12 * n) rd = tcnt[n];
                    if(a == 32'hFFD8_0010 + 12 * n) rd = {16'd0, tcr[n]};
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
        q_v <= 1'b0; q_write <= 1'b0; q_addr <= 32'd0; si <= 7'd0; q_wdata <= 32'd0; q_wstrb <= 4'd0;
        sv <= 64'd0;
        pctra <= 32'd0; pdtra <= 16'd0;
        dsar2 <= 32'd0; dtcr2 <= 32'd0; dchcr2 <= 32'd0; dmaor <= 32'd0;
        ipra <= 16'd0; tstr <= 8'd0;
        for(int n = 0; n < 3; n++) begin tcor[n] <= 32'hFFFF_FFFF; tcnt[n] <= 32'hFFFF_FFFF; tcr[n] <= 16'd0; end
        scfsr2 <= 16'h0060; scssr1 <= 8'h84;
        rx_wp <= 4'd0; rx_rp <= 4'd0; rx_n <= 5'd0; ipr_scif <= 4'd0; sc_rie <= 1'b0; sc_re <= 1'b0; sc_rfrst <= 1'b0;
        presc <= 10'd0;
        o_SCIF_TX_VALID <= 1'b0; o_SCIF_TX_DATA <= 8'd0;
    end
    else if(cen) begin
        //the bus
        if(busy && BUS.rsp_ready) busy <= 1'b0;
        q_v <= BUS.req_valid && BUS.req_ready;
        if(BUS.req_ready) begin
            q_write <= BUS.req_write;
            q_addr  <= BUS.req_addr;
            si      <= sidx({BUS.req_addr[31:2], 2'b00});
            q_wdata <= BUS.req_wdata;
            q_wstrb <= BUS.req_wstrb;
        end
        if(q_v) begin
            busy  <= 1'b1;
            rsp_q <= q_write ? 32'd0 : rd;
        end
        o_SCIF_TX_VALID <= 1'b0;

        //the SCIF's receive FIFO: a character in, the oldest read out (SCFRDR2)
        begin
            logic push, pop;
            push = i_SCIF_RX_VALID && sc_re && !sc_rfrst && rx_n != 5'd16;
            pop  = q_v && !q_write && a == 32'hFFE8_0014 && rx_n != 5'd0;
            if(push) rx_wp <= rx_wp + 4'd1;
            if(pop)  rx_rp <= rx_rp + 4'd1;
            rx_n <= rx_n + {4'd0, push} - {4'd0, pop};
            if(sc_rfrst) begin rx_wp <= 4'd0; rx_rp <= 4'd0; rx_n <= 5'd0; end
        end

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
            dsar2     <= dsar2 + i_CH2_LEN;
            dtcr2     <= 32'd0;
            dchcr2[1] <= 1'b1;                                  //TE
        end

        //software writes (after the above: a write wins its clock)
        if(wr) begin
            if(si[6]) sv[si[5:0]] <= 1'b1;                      //(its word is written below)
            case(a)
                32'hFF80_002C: pctra <= upd(pctra, 32'hFFFF_FFFF);
                32'hFF80_0030: pdtra <= upd({16'd0, pdtra}, 32'h0000_FFFF);
                32'hFFA0_0020: dsar2  <= upd(dsar2, 32'hFFFF_FFFF);
                32'hFFA0_0028: dtcr2  <= upd(dtcr2, 32'h00FF_FFFF);
                32'hFFA0_002C: dchcr2 <= upd(dchcr2, 32'hFF0A_FFF7);
                32'hFFA0_0040: dmaor <= upd(dmaor, 32'h0000_8307);
                32'hFFD0_0004: ipra  <= upd({16'd0, ipra}, 32'h0000_FFFF);
                32'hFFD8_0004: tstr  <= upd({24'd0, tstr}, 32'h0000_0007);
                32'hFFE8_000C: if(q_wstrb[0]) begin
                    o_SCIF_TX_VALID <= 1'b1;
                    o_SCIF_TX_DATA  <= q_wdata[7:0];
                end
                //SCFSR2: a status bit is cleared by writing 0 to it; TDFE and TEND read 1 anyway
                32'hFFE8_0010: if(q_wstrb[0]) scfsr2 <= scfsr2 & {8'hFF, q_wdata[7:0]};
                32'hFFE0_0010: if(q_wstrb[0]) scssr1 <= scssr1 & q_wdata[7:0];
                //(their st words are written too, below)
                32'hFFD0_000C: if(q_wstrb[0]) ipr_scif <= q_wdata[7:4];
                32'hFFE8_0008: if(q_wstrb[0]) begin sc_rie <= q_wdata[6]; sc_re <= q_wdata[4]; end
                32'hFFE8_0018: if(q_wstrb[0]) sc_rfrst <= q_wdata[1];
                default:
                    for(int n = 0; n < 3; n++) begin
                        if(a == 32'hFFD8_0008 + 12 * n) tcor[n] <= upd(tcor[n], 32'hFFFF_FFFF);
                        if(a == 32'hFFD8_000C + 12 * n) tcnt[n] <= upd(tcnt[n], 32'hFFFF_FFFF);
                        //TCR: UNF (bit 8) and ICPF (bit 9) only clear by writing 0
                        if(a == 32'hFFD8_0010 + 12 * n)
                            tcr[n] <= (upd({16'd0, tcr[n]}, 32'h0000_00FF) & ~32'h300) |
                                      ({16'd0, tcr[n]} & 32'h300 & (q_wstrb[1] ? q_wdata : 32'hFFFF_FFFF));
                    end
            endcase
        end
    end
end
//a storage-only register's write: the word as it reads now, changed within its mask. Into the RAM a clock later, from
//registers (2026-12-28): the next request is registered two clocks after this one at the soonest (busy between them)
logic           st_we_q;
logic   [5:0]   st_wa_q;
logic   [31:0]  st_wd_q;
always_ff @(posedge i_CLK or negedge i_RST_n)
    if(!i_RST_n) st_we_q <= 1'b0;
    else if(cen) st_we_q <= wr && si[6];
always_ff @(posedge i_CLK) if(cen) begin
    st_wa_q <= si[5:0];
    st_wd_q <= upd(sq, smask(si[5:0]));
    if(st_we_q) st[st_wa_q] <= st_wd_q;
end
//synthesis translate_off
always @(posedge i_CLK) if(i_RST_n && cen && q_v && st_we_q) $fatal(1, "sh4_periph: a request right behind a write");
//synthesis translate_on
//a received character into the FIFO (its count and pointers above)
always_ff @(posedge i_CLK)
    if(cen && i_SCIF_RX_VALID && sc_re && !sc_rfrst && rx_n != 5'd16) rxf[rx_wp] <= i_SCIF_RX_DATA;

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
        //UNF with UNIE: TUNIn. Not while a write is under way (wr): one that clears the flag, or lowers the level, must be
        //seen by an RTE right behind it, as when the request was not registered.
        if(tcr[n][8] && tcr[n][5] && !wr && p > lvl) begin
            lvl  = p;
            code = 12'h400 | (12'(n) << 5);
        end
    end
    //RDF or DR with RIE: RXI (not while a write is under way, nor while the FIFO is being emptied: as the timers)
    if(sc_rie && rx_n != 5'd0 && !sc_rfrst && !wr && ipr_scif > lvl) begin
        lvl  = ipr_scif;
        code = 12'h720;
    end
    o_INT_VALID = lvl != 4'd0;
    o_INT_LEVEL = lvl;
    o_INT_CODE  = code;
end

endmodule

`default_nettype none
