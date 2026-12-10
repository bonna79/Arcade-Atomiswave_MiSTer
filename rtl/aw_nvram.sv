// aw_nvram.sv: the backup SRAM (128 KB at 0x00200000, in DDR3 at SRAM_BASE) to and from the SD card, as Main_MiSTer
// does it for an .mra's <nvram index= size=>: when a game is loaded it sends the saved file (an ioctl download with that
// index, a byte at a time, the machine held), and when the OSD opens after the core asked for it (ioctl_upload_req) it
// reads it back (an upload: a byte each ioctl_rd, the address then moving on). The owner's PGM2 and Atari GX2 cores do
// the same with their battery RAM in block RAM; here it is in DDR3, behind the loader's master of the arbiter.
//   - clr (a game's load begins): the 128 KB zeroed, so that a game without a saved file starts from a clear backup
//     memory (the BIOS then sets it up), not from the last game's.
//   - the download: each byte written with its byte enable; `stall` (ioctl_wait) while one is still on its way.
//   - the upload: the word holding the byte asked for and the one after it are kept read ahead in two entries, so the
//     byte is there long before Main's next transfer asks for the one after (each comes over SPI, many clocks apart);
//     `stall` while the one asked for is not there yet.
// own: the master is this module's this clock (aw_sys: the machine held, or running with the header read done).
`default_nettype none
module aw_nvram #(parameter logic [25:0] SRAM_BASE = 26'h334_4000) (
	input  logic        clk,
	input  logic        rst,
	input  logic        clr,
	input  logic        dl,             // the download is on (index matched)
	input  logic        wr,             // a byte of it
	input  logic        ul,             // the upload is on
	input  logic [16:0] addr,           // ioctl_addr
	input  logic  [7:0] wdata,
	output logic  [7:0] rdata,          // ioctl_din
	output logic        stall,          // ioctl_wait
	output logic        busy,           // clearing (the loader's master is in use)
	input  logic        own,
	output logic        m_rd,
	output logic        m_we,
	output logic [25:0] m_addr,
	output logic [63:0] m_wdata,
	output logic  [7:0] m_be,
	input  logic        m_busy,
	input  logic        m_rvalid,
	input  logic [63:0] m_rdata
);
	// clearing: the next word to zero
	logic        cl;
	logic [13:0] cl_i;
	// a downloaded byte on its way
	logic        wp;
	logic [16:0] wp_a;
	logic  [7:0] wp_d;
	// the upload's two entries and the read on its way
	logic        ev [0:1];
	logic [13:0] ei [0:1];
	logic [63:0] ed [0:1];
	logic        ro;                    // a read is out (its data to come)
	logic        rs;                    // into entry rs
	logic [13:0] ri;
	// the watchdog (below): clocks stall has been up, and given up
	logic [19:0] wdg;
	logic        dead;
	wire  [13:0] w0 = addr[16:3], w1 = addr[16:3] + 14'd1;
	wire         h00 = ev[0] && ei[0] == w0, h10 = ev[1] && ei[1] == w0;
	wire         h01 = ev[0] && ei[0] == w1, h11 = ev[1] && ei[1] == w1;
	wire         have0 = h00 || h10, have1 = h01 || h11;
	wire  [63:0] wd = h00 ? ed[0] : ed[1];
	assign rdata = dead ? 8'd0 : wd[{addr[2:0], 3'b000} +: 8];
	// what the upload asks for next: the word in use, else the one after it (into the entry not holding the first)
	wire         need = ul && !ro && (!have0 || !have1);
	wire  [13:0] ni = !have0 ? w0 : w1;
	wire         ns = !have0 ? (h01 ? 1'b1 : h11 ? 1'b0 : 1'b0) : (h00 ? 1'b1 : 1'b0);
	// the request goes out a clock after it is known (need_q, ni_q, ns_q): `addr` is hps_io's ioctl_addr, and from it
	// through these compares the master's m_rd reached the arbiter and everything the arbiter's grant reaches in one
	// clock (2026-12-10: two thirds of the system clock's 300 worst paths in builds b to h, -1.9 ns). A request a
	// clock stale reads a word no longer asked for, at most once for each move of addr; what the upload is given
	// (rdata, stall) is still decided from addr itself.
	logic        need_q, ns_q;
	logic [13:0] ni_q;

	// Main_MiSTer waits while `stall` (ioctl_wait) is up, in every transfer, so it is up only where it must be: the
	// clear still running when the file's bytes come (dl), a byte of the download on its way, an upload's byte not read
	// yet; never while the ROMs load (they go to DDR3 past the core). And a watchdog: stall held for 2^20 clocks (13 ms)
	// gives up (`dead`) until the next clr: the clear and the download stop, the upload's bytes read 0. A DDR3 port left
	// stuck by a core that failed (at 115.7 MHz on the owner's board, 2026-11-30: every later load then hung Main_MiSTer
	// on this wait, the clear never ending) can then not freeze Main_MiSTer.
	wire         stall_raw = (cl && dl) || wp || (ul && !have0);
	assign busy  = cl;
	assign stall = stall_raw && !dead;
	assign m_we    = own && !dead && (cl || wp);
	assign m_rd    = own && !dead && !cl && !wp && need_q && !ro;
	assign m_addr  = SRAM_BASE + {12'd0, cl ? cl_i : m_we ? wp_a[16:3] : ni_q};
	assign m_wdata = cl ? 64'd0 : {8{wp_d}};
	assign m_be    = cl ? 8'hFF : 8'd1 << wp_a[2:0];

	always_ff @(posedge clk) begin
		if (cl && own && !m_busy) begin cl_i <= cl_i + 14'd1; if (&cl_i) cl <= 1'b0; end
		if (dead) begin cl <= 1'b0; wp <= 1'b0; end           // (before clr: a new load starts afresh)
		if (rst || clr) begin wdg <= '0; dead <= 1'b0; end
		else if (stall_raw && !dead) begin wdg <= wdg + 20'd1; if (&wdg) dead <= 1'b1; end
		else wdg <= '0;
		if (clr) begin cl <= 1'b1; cl_i <= 14'd0; ev[0] <= 1'b0; ev[1] <= 1'b0; end
		if (!cl && wp && own && !m_busy) wp <= 1'b0;
		if (dl && wr) begin wp <= 1'b1; wp_a <= addr; wp_d <= wdata; end
		if (dl) begin ev[0] <= 1'b0; ev[1] <= 1'b0; end        // what was read ahead may be stale now
		need_q <= need; ns_q <= ns; ni_q <= ni;
		if (m_rd && !m_busy) begin ro <= 1'b1; rs <= ns_q; ri <= ni_q; end
		if (ro && m_rvalid) begin ro <= 1'b0; ev[rs] <= 1'b1; ei[rs] <= ri; ed[rs] <= m_rdata; end
		if (!ul && !ro) begin ev[0] <= 1'b0; ev[1] <= 1'b0; end  // an upload starts afresh (the game writes between)
		if (rst) begin need_q <= 1'b0; cl <= 1'b0; wp <= 1'b0; ro <= 1'b0; ev[0] <= 1'b0; ev[1] <= 1'b0; end
	end
endmodule
`default_nettype wire
