`default_nettype none

/*
    SH-4 port: the RAM of the SH-4 caches (sh4_cache.sv), one module for every array.

    1R1W, registered read, single clock with an enable, like HS3's cache_mem.sv, and coded the way that file found
    Quartus needs: a read of the address being written at the same edge returns the NEW data through a soft bypass (the
    collision and the written word registered, muxed over the RAM's q per lane), so a resolve never sees a word older
    than the last commit. BL byte lanes of DW/BL bits each:
      BL = 1  (tags, valid bits, the instruction cache's words): inferred M10K, "no_rw_check" - the bypass covers the
              whole entry, so the RAM's own colliding read is never used.
      BL > 1  (the operand cache's words): a sub-word store's unwritten lanes are read from the RAM on a collision, so
              its mixed-port read-during-write must be OLD_DATA, which inference cannot express (HS3's finding,
              cache_mem.sv): altsyncram directly, the behavioral twin under Verilator.
    Powers up to zero (block RAM), so every line starts invalid.
    LATE_BYP = 1, for a read address that comes late in its clock (the instruction cache's, from the branch predictor's
    next fetch): the collision is found after the edge, from the two addresses registered, not before it from the live
    ones, which takes the 10-bit compare off the address's path. The same logic, a clock's registers moved: the
    registered compare is done long before the RAM's own data comes out, which the bypass is muxed over.
    EXT_EQ = 1: the compare of the two addresses is made outside, on i_EQ (the operand cache's, sh4_cache.sv).
*/

module sh4_ram_wt #(
    parameter int AW = 9,           //address bits (2**AW entries)
    parameter int DW = 32,          //data bits
    parameter int BL = 1,           //write lanes (DW/BL bits each)
    parameter bit LATE_BYP = 1'b0,  //the collision from the registered addresses (above)
    parameter bit EXT_EQ = 1'b0     //i_EQ is i_WADDR == i_RADDR (above)
) (
    input   wire                i_CLK,
    input   wire                i_EN,
    input   wire    [AW-1:0]    i_RADDR,
    input   wire                i_EQ,       //(read with EXT_EQ alone)
    input   wire                i_WE,
    input   wire    [BL-1:0]    i_BWE,      //lane enables (ignored when !i_WE)
    input   wire    [AW-1:0]    i_WADDR,
    input   wire    [DW-1:0]    i_DI,
    output  wire    [DW-1:0]    o_DO
);

localparam int LW = DW / BL;

logic   [DW-1:0]    rd_q;
logic   [DW-1:0]    di_q;
wire    [BL-1:0]    byp_q;          //per-lane collision: this edge wrote the cell being read

always_ff @(posedge i_CLK) if(i_EN) di_q <= i_DI;

generate
if(LATE_BYP) begin : g_late
    logic   [AW-1:0]    ra_q, wa_q;
    logic               we_q;
    logic   [BL-1:0]    bwe_q;
    always_ff @(posedge i_CLK) if(i_EN) begin
        ra_q  <= i_RADDR;
        wa_q  <= i_WADDR;
        we_q  <= i_WE;
        bwe_q <= i_BWE;
    end
    assign byp_q = {BL{we_q && (wa_q == ra_q)}} & bwe_q;
end
else begin : g_early
    logic   [BL-1:0]    byp_r;
    wire                eq = EXT_EQ ? i_EQ : i_WADDR == i_RADDR;
    always_ff @(posedge i_CLK) if(i_EN) byp_r <= {BL{i_WE && eq}} & i_BWE;
    //synthesis translate_off
    always @(posedge i_CLK) if(i_EN && EXT_EQ && i_WE && i_EQ !== (i_WADDR == i_RADDR))
        $fatal(1, "sh4_ram_wt: i_EQ is not the compare of the addresses");
    //synthesis translate_on
    assign byp_q = byp_r;
end
endgenerate

generate
if(BL == 1) begin : g_whole
    (* ramstyle = "M10K, no_rw_check" *) logic [DW-1:0] ram [0:(1 << AW) - 1];
    always_ff @(posedge i_CLK) if(i_EN) begin
        if(i_WE && i_BWE[0]) ram[i_WADDR] <= i_DI;
        rd_q <= ram[i_RADDR];
    end
end
else begin : g_lanes
`ifdef VERILATOR
    logic [BL-1:0][LW-1:0] ram [0:(1 << AW) - 1];
    always_ff @(posedge i_CLK) if(i_EN) begin
        for(int b = 0; b < BL; b++)
            if(i_WE && i_BWE[b]) ram[i_WADDR][b] <= i_DI[b*LW +: LW];
        rd_q <= ram[i_RADDR];
    end
`else
    altsyncram #(
        .operation_mode                     ("DUAL_PORT"),
        .width_a                            (DW),
        .widthad_a                          (AW),
        .numwords_a                         (1 << AW),
        .width_byteena_a                    (BL),
        .byte_size                          (LW),
        .width_b                            (DW),
        .widthad_b                          (AW),
        .numwords_b                         (1 << AW),
        .address_reg_b                      ("CLOCK0"),
        .outdata_reg_b                      ("UNREGISTERED"),
        .read_during_write_mode_mixed_ports ("OLD_DATA"),
        .ram_block_type                     ("M10K"),
        .intended_device_family             ("Cyclone V"),
        .lpm_type                           ("altsyncram")
    ) u_ram (
        .clock0     (i_CLK),
        .clocken0   (i_EN),
        .wren_a     (i_WE),
        .address_a  (i_WADDR),
        .data_a     (i_DI),
        .byteena_a  (i_BWE),
        .address_b  (i_RADDR),
        .q_b        (rd_q)
    );
`endif
end
endgenerate

genvar g;
generate
    for(g = 0; g < BL; g = g + 1) begin : g_lane
        assign o_DO[g*LW +: LW] = byp_q[g] ? di_q[g*LW +: LW] : rd_q[g*LW +: LW];
    end
endgenerate

endmodule

`default_nettype none
