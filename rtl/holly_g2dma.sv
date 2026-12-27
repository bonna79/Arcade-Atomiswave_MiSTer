// holly_g2dma.sv: Holly's G2 DMA channel 0 (to and from the AICA's sound RAM), as Flycast's Write_SB_ADST
// (aica_if.cpp): SB_ADLEN bytes (a multiple of 32) from SB_ADSTAR (system memory) to SB_ADSTAG (the G2 side), the other
// way when SB_ADDIR is 1. Addresses through aw_pkg::ddr_map: main RAM, video memory over the 64-bit path, sound RAM;
// a beat whose address maps nowhere is read as 0 or not written. Bursts of up to 16 beats within the 128-byte lines of
// both sides, through a 16-beat buffer. The beats go at DDR3 speed, but done (holly_sb ad_done: SB_ADST back to 0,
// ISTNRM bit 15) waits for the time the G2 bus takes too, Flycast's 4 SH-4 clocks a byte (50 MB/s; 52 system clocks
// at 81 MHz for each 32 bytes: 82 us for 4 KB). Done after a few microseconds, Fist of the North Star's music
// stopped for good now and then: a vertical blank taken just after the sound driver started a refill found the
// transfer over, and the library's polling path (with interrupts masked) ran the completion callback before the
// driver had finished its own bookkeeping for that start, so it never started another refill (2026-12-04).
`default_nettype none
module holly_g2dma
	import aw_pkg::*;
(
	input  logic        clk,
	input  logic        rst,
`ifdef AW_DBGG2
	input  logic        slow,           // a debug build's switch (AW_DBGG2): 240 system clocks a 32 bytes (10.8 MB/s,
	                                    // about SEGA's 11.3 MB/s for AICA DMA) instead of Flycast's 52
`endif
	input  logic        start,          // holly_sb ad_start
	input  logic [31:0] adstag,
	input  logic [31:0] adstar,
	input  logic [31:0] adlen,
	input  logic        addir,
	output logic        done,

	output logic        m_rd,
	output logic        m_we,
	output logic [25:0] m_addr,
	output logic [7:0]  m_burst,
	output logic [63:0] m_wdata,
	output logic [7:0]  m_be,
	input  logic        m_busy,
	input  logic        m_rvalid,
	input  logic [63:0] m_rdata
);
	typedef enum logic [2:0] { S_IDLE, S_GO, S_RD, S_RDW, S_WR, S_DONE } st_t;
	st_t st;
	logic [28:0] src, dst;
	logic [24:0] left;                  // beats
	logic [4:0]  n, k;                  // the chunk's beats; beats come / gone
	logic [63:0] buf_m [0:15];
	logic        s_hit, d_hit;
	logic [25:0] s_w, d_w;
`ifdef AW_DBGG2
	logic [27:0] bus_t;
`else
	logic [25:0] bus_t;                 // system clocks the G2 bus still takes (52 a 32 bytes)
`endif

	wire rd_take = m_rd && !m_busy;
	wire wr_take = m_we && !m_busy;

	always_comb
	begin
		m_rd = (st == S_RD);
		m_we = (st == S_WR);
		m_addr = (st == S_WR) ? d_w : s_w;
		m_burst = {3'd0, n};
		m_wdata = s_hit ? buf_m[k[3:0]] : 64'd0;      // a source that maps nowhere reads as 0
		m_be = d_hit ? 8'hFF : 8'h00;
	end

	always_ff @(posedge clk)
	begin
		done <= 1'b0;
		if (bus_t != 26'd0) bus_t <= bus_t - 26'd1;
		case (st)
			S_IDLE:
				if (start)
				begin
					src <= addir ? adstag[28:0] : adstar[28:0];
					dst <= addir ? adstar[28:0] : adstag[28:0];
					left <= {3'b0, adlen[24:5], 2'd0};
`ifdef AW_DBGG2
					bus_t <= slow ? {adlen[24:5], 8'd0} - {4'd0, adlen[24:5], 4'd0}
					              : {adlen[24:5], 5'd0} + {1'b0, adlen[24:5], 4'd0} + {3'b0, adlen[24:5], 2'd0};
`else
					bus_t <= {adlen[24:5], 5'd0} + {1'b0, adlen[24:5], 4'd0} + {3'b0, adlen[24:5], 2'd0};
`endif
					st <= S_GO;
				end
			S_GO:
				if (left == 25'd0) st <= S_DONE;
				else
				begin
					logic [4:0] ns, nd, c;
					logic [26:0] ms, md;
					ns = 5'd16 - {1'b0, src[6:3]};
					nd = 5'd16 - {1'b0, dst[6:3]};
					c = (ns < nd) ? ns : nd;
					if ({20'd0, c} > left) c = left[4:0];
					n <= c;
					ms = ddr_map(src); md = ddr_map(dst);
					s_hit <= ms[26]; s_w <= ms[25:0];
					d_hit <= md[26]; d_w <= md[25:0];
					k <= 5'd0;
					st <= ms[26] ? S_RD : S_WR;
				end
			S_RD:
				if (rd_take) st <= S_RDW;
			S_RDW:
				if (m_rvalid)
				begin
					buf_m[k[3:0]] <= m_rdata;
					k <= k + 5'd1;
					if (k + 5'd1 == n) begin k <= 5'd0; st <= S_WR; end
				end
			S_WR:
				if (wr_take)
				begin
					k <= k + 5'd1;
					if (k + 5'd1 == n)
					begin
						src <= src + {21'd0, n, 3'd0};
						dst <= dst + {21'd0, n, 3'd0};
						left <= left - {20'd0, n};
						st <= S_GO;
					end
				end
			S_DONE:
				if (bus_t == 26'd0)
				begin
					done <= 1'b1;
					st <= S_IDLE;
				end
			default: st <= S_IDLE;
		endcase
		if (rst) begin st <= S_IDLE; bus_t <= '0; end
	end
endmodule
`default_nettype wire
