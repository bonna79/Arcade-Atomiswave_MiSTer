`default_nettype none

/*
    SH-4 port (atomiswave-mister): the pipe's two L buses (data on D, fetches on I, int_pipe.sv)
    merged into HS3's one, for HS3's cache.sv (cpu_core with SH4 = 0, HS3's own bench). It
    rebuilds HS3's bus exactly: the data side's req_fetch (the pipe's !l_is_data) picks the
    side, data first; the address is the data side's, which is the AGU's output, and that is
    the fetch address whenever no data access is up; a response goes back by rsp_fetch.
*/
module lbus_merge (
    LBus.slave              D,
    LBus.slave              I,
    LBus.master             M
);

assign  M.req_valid     = D.req_fetch ? I.req_valid : D.req_valid;
assign  M.req_addr      = D.req_addr;
assign  M.req_addr_idx  = D.req_addr_idx;
assign  M.req_fetch     = D.req_fetch;
assign  M.req_write     = D.req_write;
assign  M.req_size      = D.req_size;
assign  M.req_lock      = D.req_lock;
assign  M.req_wdata     = D.req_wdata;
assign  M.req_wstrb     = D.req_wstrb;
assign  M.rsp_ready     = M.rsp_fetch ? I.rsp_ready : D.rsp_ready;

assign  D.req_ready     = M.req_ready;
assign  I.req_ready     = M.req_ready && D.req_fetch;

assign  D.rsp_valid     = M.rsp_valid && !M.rsp_fetch;
assign  D.rsp_fetch     = 1'b0;
assign  D.rsp_dfault    = M.rsp_dfault;
assign  D.rsp_ifault    = 1'b0;
assign  D.rsp_rdata     = M.rsp_rdata;
assign  D.rsp_inst      = 16'd0;
assign  D.rsp_inst_sib  = 16'd0;
assign  D.rsp_pair      = 1'b0;
assign  D.rsp_rdata_hit = M.rsp_rdata_hit;
assign  D.rsp_rdata_miss= M.rsp_rdata_miss;
assign  D.rsp_hit_d     = M.rsp_hit_d;

assign  I.rsp_valid     = M.rsp_valid && M.rsp_fetch;
assign  I.rsp_fetch     = 1'b1;
assign  I.rsp_dfault    = 1'b0;
assign  I.rsp_ifault    = M.rsp_ifault;
assign  I.rsp_rdata     = 32'd0;
assign  I.rsp_inst      = M.rsp_inst;
assign  I.rsp_inst_sib  = M.rsp_inst_sib;
assign  I.rsp_pair      = M.rsp_pair;
assign  I.rsp_rdata_hit = 32'd0;
assign  I.rsp_rdata_miss= {M.rsp_inst, M.rsp_inst_sib};   //fetch split feed: the merged word on the miss arm
assign  I.rsp_hit_d     = 1'b0;

endmodule

`default_nettype wire
