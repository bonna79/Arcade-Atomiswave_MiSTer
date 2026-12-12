// aw_cart.sv: the Atomiswave cartridge board and its G1 DMA, as Flycast's AWCartridge (awcartridge.cpp) and
// its cartridge DMA scheduling do them; the decryption is Andreas Naive's (MAME's awboard.cpp, Flycast's copy).
//
// The cartridge image lies in DDR3 at CART_BASE as MAME's "rom_board" region (byte 0 = offset 0), `rom_size` bytes,
// little-endian 16-bit words. The game's key (`key`, MAME's ROM_PARAMETER ":rom_board:key") selects one of four bit
// permutations, one of four S-box sets and one of the XOR words; a word at word address a decrypts with a as well.
//
// Registers (aw_bus dev 1, 0x005F7000-0x005F70FF; 16-bit, the low half of each longword):
//   0x00 EPR offset low, 0x04 high     the word offset of EPR reads (header and program, the area below mpr_offset)
//   0x0C MPR record index              DMA from mpr_offset + index * 64 (the file system's records)
//   0x10 MPR first file index          the record holding the first file's offset; with
//   0x14 MPR file offset low, 0x18 high   DMA from mpr_offset + that offset + file offset * 2
//   0x80 PIO data                      read: the raw (not decrypted) word at the EPR offset (+ the bank's 64 MB when it
//                                      lies in the MPR area); write: at EPR offset 0x7FFFFF it selects the bank (0-3)
// Anything else reads 0xFFFF. mpr_offset is the decrypted longword at byte 0x58 of the image, read after reset.
// Every register write recomputes the DMA's offset and limit (recalc_dma_offset); for the file registers that reads the
// first file's record (two decrypted words). A write is answered when that is done.
//
// G1 DMA (holly_sb gd_start; SB_GDSTAR, SB_GDLEN rounded up to 32 bytes): in chunks of up to 32 bytes (fewer at the
// DMA's limit), decrypted from the DMA offset and written to main RAM from SB_GDSTAR, a 64-bit beat read, its words
// decrypted one in two clocks and each four written as a beat (2026-12-12, for room: a chunk's five beats and sixteen
// words were held in registers; about 25 MB/s now, Flycast's pace is 7); at the limit the rest is zeros
// (a chunk the limit cuts short is its data words, then zeros: Flycast writes zeros in 8-byte steps from the cut, up to
// 6 bytes past the transfer's end).
// No speed limit (Flycast paces it at 7 MB/s; this runs at DDR3 speed).
`default_nettype none
module aw_cart #(
	parameter logic [25:0] CART_BASE = 26'h080_0000,    // 64-bit words in the window at byte 0x20000000
	parameter logic [25:0] MAIN_BASE = 26'h300_0000
) (
	input  logic        clk,
	input  logic        rst,
	input  logic [7:0]  key,
	input  logic [31:0] rom_size,       // bytes

	// registers
	input  logic        r_req,
	input  logic        r_we,
	input  logic [7:0]  r_addr,         // byte offset in the block
	input  logic [15:0] r_wdata,
	output logic        r_ack,
	output logic [31:0] r_rdata,

	// G1 DMA (holly_sb)
	input  logic        gd_start,
	input  logic [31:0] gdstar,
	input  logic [31:0] gdlen,
	output logic        gd_done,

	// DDR3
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
	// ---------------------------------------------------------------- the decryption
	// the S-boxes (MAME's sboxes_table), generated
	function automatic logic [4:0] sb00(input logic [4:0] v);
		case (v)
			5'd0: return 5'd11; 5'd1: return 5'd8; 5'd2: return 5'd6; 5'd3: return 5'd25; 5'd4: return 5'd2; 5'd5: return 5'd7; 5'd6: return 5'd23; 5'd7: return 5'd28;
			5'd8: return 5'd5; 5'd9: return 5'd10; 5'd10: return 5'd21; 5'd11: return 5'd20; 5'd12: return 5'd1; 5'd13: return 5'd26; 5'd14: return 5'd17; 5'd15: return 5'd19;
			5'd16: return 5'd14; 5'd17: return 5'd27; 5'd18: return 5'd22; 5'd19: return 5'd30; 5'd20: return 5'd15; 5'd21: return 5'd4; 5'd22: return 5'd9; 5'd23: return 5'd24;
			5'd24: return 5'd31; 5'd25: return 5'd3; 5'd26: return 5'd16; 5'd27: return 5'd12; 5'd28: return 5'd0; 5'd29: return 5'd18; 5'd30: return 5'd29; 5'd31: return 5'd13;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb01(input logic [3:0] v);
		case (v)
			4'd0: return 4'd13; 4'd1: return 4'd5; 4'd2: return 4'd9; 4'd3: return 4'd6; 4'd4: return 4'd4; 4'd5: return 4'd2; 4'd6: return 4'd11; 4'd7: return 4'd10;
			4'd8: return 4'd12; 4'd9: return 4'd0; 4'd10: return 4'd8; 4'd11: return 4'd1; 4'd12: return 4'd3; 4'd13: return 4'd14; 4'd14: return 4'd15; 4'd15: return 4'd7;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb02(input logic [3:0] v);
		case (v)
			4'd0: return 4'd1; 4'd1: return 4'd13; 4'd2: return 4'd11; 4'd3: return 4'd3; 4'd4: return 4'd8; 4'd5: return 4'd7; 4'd6: return 4'd9; 4'd7: return 4'd10;
			4'd8: return 4'd12; 4'd9: return 4'd15; 4'd10: return 4'd4; 4'd11: return 4'd14; 4'd12: return 4'd0; 4'd13: return 4'd5; 4'd14: return 4'd6; 4'd15: return 4'd2;
			default: return '0;
		endcase
	endfunction
	function automatic logic [2:0] sb03(input logic [2:0] v);
		case (v)
			3'd0: return 3'd3; 3'd1: return 3'd0; 3'd2: return 3'd5; 3'd3: return 3'd6; 3'd4: return 3'd2; 3'd5: return 3'd4; 3'd6: return 3'd1; 3'd7: return 3'd7;
			default: return '0;
		endcase
	endfunction
	function automatic logic [4:0] sb10(input logic [4:0] v);
		case (v)
			5'd0: return 5'd9; 5'd1: return 5'd15; 5'd2: return 5'd28; 5'd3: return 5'd7; 5'd4: return 5'd13; 5'd5: return 5'd24; 5'd6: return 5'd2; 5'd7: return 5'd23;
			5'd8: return 5'd21; 5'd9: return 5'd1; 5'd10: return 5'd22; 5'd11: return 5'd16; 5'd12: return 5'd18; 5'd13: return 5'd8; 5'd14: return 5'd17; 5'd15: return 5'd31;
			5'd16: return 5'd27; 5'd17: return 5'd6; 5'd18: return 5'd30; 5'd19: return 5'd12; 5'd20: return 5'd4; 5'd21: return 5'd20; 5'd22: return 5'd5; 5'd23: return 5'd19;
			5'd24: return 5'd0; 5'd25: return 5'd25; 5'd26: return 5'd3; 5'd27: return 5'd29; 5'd28: return 5'd10; 5'd29: return 5'd14; 5'd30: return 5'd11; 5'd31: return 5'd26;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb11(input logic [3:0] v);
		case (v)
			4'd0: return 4'd5; 4'd1: return 4'd2; 4'd2: return 4'd13; 4'd3: return 4'd11; 4'd4: return 4'd8; 4'd5: return 4'd6; 4'd6: return 4'd12; 4'd7: return 4'd1;
			4'd8: return 4'd4; 4'd9: return 4'd3; 4'd10: return 4'd0; 4'd11: return 4'd10; 4'd12: return 4'd14; 4'd13: return 4'd15; 4'd14: return 4'd7; 4'd15: return 4'd9;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb12(input logic [3:0] v);
		case (v)
			4'd0: return 4'd11; 4'd1: return 4'd6; 4'd2: return 4'd10; 4'd3: return 4'd0; 4'd4: return 4'd12; 4'd5: return 4'd1; 4'd6: return 4'd8; 4'd7: return 4'd14;
			4'd8: return 4'd2; 4'd9: return 4'd9; 4'd10: return 4'd13; 4'd11: return 4'd3; 4'd12: return 4'd7; 4'd13: return 4'd4; 4'd14: return 4'd15; 4'd15: return 4'd5;
			default: return '0;
		endcase
	endfunction
	function automatic logic [2:0] sb13(input logic [2:0] v);
		case (v)
			3'd0: return 3'd1; 3'd1: return 3'd5; 3'd2: return 3'd6; 3'd3: return 3'd2; 3'd4: return 3'd4; 3'd5: return 3'd7; 3'd6: return 3'd3; 3'd7: return 3'd0;
			default: return '0;
		endcase
	endfunction
	function automatic logic [4:0] sb20(input logic [4:0] v);
		case (v)
			5'd0: return 5'd17; 5'd1: return 5'd25; 5'd2: return 5'd29; 5'd3: return 5'd27; 5'd4: return 5'd5; 5'd5: return 5'd11; 5'd6: return 5'd10; 5'd7: return 5'd21;
			5'd8: return 5'd2; 5'd9: return 5'd8; 5'd10: return 5'd13; 5'd11: return 5'd0; 5'd12: return 5'd30; 5'd13: return 5'd3; 5'd14: return 5'd14; 5'd15: return 5'd16;
			5'd16: return 5'd22; 5'd17: return 5'd1; 5'd18: return 5'd7; 5'd19: return 5'd15; 5'd20: return 5'd31; 5'd21: return 5'd18; 5'd22: return 5'd4; 5'd23: return 5'd20;
			5'd24: return 5'd9; 5'd25: return 5'd19; 5'd26: return 5'd26; 5'd27: return 5'd24; 5'd28: return 5'd23; 5'd29: return 5'd28; 5'd30: return 5'd12; 5'd31: return 5'd6;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb21(input logic [3:0] v);
		case (v)
			4'd0: return 4'd15; 4'd1: return 4'd3; 4'd2: return 4'd2; 4'd3: return 4'd11; 4'd4: return 4'd7; 4'd5: return 4'd14; 4'd6: return 4'd6; 4'd7: return 4'd12;
			4'd8: return 4'd1; 4'd9: return 4'd13; 4'd10: return 4'd0; 4'd11: return 4'd8; 4'd12: return 4'd9; 4'd13: return 4'd4; 4'd14: return 4'd10; 4'd15: return 4'd5;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb22(input logic [3:0] v);
		case (v)
			4'd0: return 4'd6; 4'd1: return 4'd12; 4'd2: return 4'd5; 4'd3: return 4'd7; 4'd4: return 4'd4; 4'd5: return 4'd8; 4'd6: return 4'd2; 4'd7: return 4'd3;
			4'd8: return 4'd1; 4'd9: return 4'd14; 4'd10: return 4'd13; 4'd11: return 4'd11; 4'd12: return 4'd9; 4'd13: return 4'd10; 4'd14: return 4'd0; 4'd15: return 4'd15;
			default: return '0;
		endcase
	endfunction
	function automatic logic [2:0] sb23(input logic [2:0] v);
		case (v)
			3'd0: return 3'd5; 3'd1: return 3'd1; 3'd2: return 3'd0; 3'd3: return 3'd3; 3'd4: return 3'd4; 3'd5: return 3'd6; 3'd6: return 3'd2; 3'd7: return 3'd7;
			default: return '0;
		endcase
	endfunction
	function automatic logic [4:0] sb30(input logic [4:0] v);
		case (v)
			5'd0: return 5'd7; 5'd1: return 5'd21; 5'd2: return 5'd9; 5'd3: return 5'd20; 5'd4: return 5'd10; 5'd5: return 5'd28; 5'd6: return 5'd31; 5'd7: return 5'd11;
			5'd8: return 5'd16; 5'd9: return 5'd15; 5'd10: return 5'd14; 5'd11: return 5'd30; 5'd12: return 5'd27; 5'd13: return 5'd23; 5'd14: return 5'd5; 5'd15: return 5'd25;
			5'd16: return 5'd0; 5'd17: return 5'd22; 5'd18: return 5'd24; 5'd19: return 5'd2; 5'd20: return 5'd6; 5'd21: return 5'd17; 5'd22: return 5'd3; 5'd23: return 5'd18;
			5'd24: return 5'd4; 5'd25: return 5'd12; 5'd26: return 5'd13; 5'd27: return 5'd19; 5'd28: return 5'd26; 5'd29: return 5'd1; 5'd30: return 5'd29; 5'd31: return 5'd8;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb31(input logic [3:0] v);
		case (v)
			4'd0: return 4'd10; 4'd1: return 4'd6; 4'd2: return 4'd5; 4'd3: return 4'd1; 4'd4: return 4'd13; 4'd5: return 4'd0; 4'd6: return 4'd9; 4'd7: return 4'd2;
			4'd8: return 4'd15; 4'd9: return 4'd14; 4'd10: return 4'd7; 4'd11: return 4'd11; 4'd12: return 4'd8; 4'd13: return 4'd3; 4'd14: return 4'd12; 4'd15: return 4'd4;
			default: return '0;
		endcase
	endfunction
	function automatic logic [3:0] sb32(input logic [3:0] v);
		case (v)
			4'd0: return 4'd8; 4'd1: return 4'd6; 4'd2: return 4'd15; 4'd3: return 4'd13; 4'd4: return 4'd2; 4'd5: return 4'd7; 4'd6: return 4'd1; 4'd7: return 4'd3;
			4'd8: return 4'd11; 4'd9: return 4'd0; 4'd10: return 4'd14; 4'd11: return 4'd10; 4'd12: return 4'd4; 4'd13: return 4'd5; 4'd14: return 4'd12; 4'd15: return 4'd9;
			default: return '0;
		endcase
	endfunction
	function automatic logic [2:0] sb33(input logic [2:0] v);
		case (v)
			3'd0: return 3'd6; 3'd1: return 3'd5; 3'd2: return 3'd4; 3'd3: return 3'd1; 3'd4: return 3'd0; 3'd5: return 3'd2; 3'd6: return 3'd3; 3'd7: return 3'd7;
			default: return '0;
		endcase
	endfunction
	function automatic logic [15:0] decrypt(input logic [15:0] c, input logic [31:0] a, input logic [7:0] k);
		logic [15:0] aux, ab;
		logic [4:0] b0; logic [3:0] b1, b2; logic [2:0] b3;
		logic [4:0] s0; logic [3:0] s1, s2; logic [2:0] s3;
		logic [15:0] x;
		// bitswap<16>(c, p[15], ..., p[0]): result bit i = c[p[i]]
		case (k[7:6])
			2'd0: aux = {c[9],c[5],c[10],c[6],c[12],c[2],c[4],c[0],c[13],c[8],c[3],c[7],c[15],c[11],c[1],c[14]};
			2'd1: aux = {c[14],c[9],c[13],c[12],c[0],c[6],c[15],c[5],c[2],c[11],c[4],c[7],c[3],c[1],c[10],c[8]};
			2'd2: aux = {c[3],c[2],c[15],c[8],c[12],c[14],c[0],c[10],c[11],c[7],c[13],c[1],c[6],c[9],c[5],c[4]};
			default: aux = {c[10],c[3],c[13],c[9],c[4],c[14],c[8],c[1],c[6],c[15],c[5],c[0],c[2],c[11],c[7],c[12]};
		endcase
		// bitswap<16>(address, 13,5,2, 14,10,9,4, 15,11,6,1, 12,8,7,3,0)
		ab = {a[13],a[5],a[2],a[14],a[10],a[9],a[4],a[15],a[11],a[6],a[1],a[12],a[8],a[7],a[3],a[0]};
		aux = aux ^ ab;
		b0 = aux[4:0]; b1 = aux[8:5]; b2 = aux[12:9]; b3 = aux[15:13];
		case (k[5:4])
			2'd0: begin
				s0 = sb00(b0); s1 = sb01(b1); s2 = sb02(b2); s3 = sb03(b3);
			end
			2'd1: begin
				s0 = sb10(b0); s1 = sb11(b1); s2 = sb12(b2); s3 = sb13(b3);
			end
			2'd2: begin
				s0 = sb20(b0); s1 = sb21(b1); s2 = sb22(b2); s3 = sb23(b3);
			end
			default: begin
				s0 = sb30(b0); s1 = sb31(b1); s2 = sb32(b2); s3 = sb33(b3);
			end
		endcase
		case (k[3:0])
			4'd2: x = 16'h97CF; 4'd3: x = 16'h4BE3; 4'd4: x = 16'h2255; 4'd5: x = 16'h8DD6;
			4'd7: x = 16'hC6A2; 4'd8: x = 16'hA1E8; 4'd9: x = 16'hB3BF; 4'd10: x = 16'h3B1A;
			4'd11: x = 16'h547A; 4'd13: x = 16'h935F; 4'd0: x = 16'h0000;
			default: x = 16'hFFFF;     // -1 in MAME's table
		endcase
		return {s3, s2, s1, s0} ^ x;
	endfunction

	// ---------------------------------------------------------------- state
	logic [31:0] epr_offset, mpr_file_offset, mpr_offset, dma_offset, dma_limit;
	logic [15:0] mpr_record_index, mpr_first_file_index;
	logic [1:0]  mpr_bank;

	// one word of the image, raw, by word address (as Flycast's address % (size / 2): one wrap)
	function automatic logic [31:0] wrapw(input logic [31:0] wa, input logic [31:0] sz);
		return ({wa[30:0], 1'b0} >= sz) ? wa - {1'b0, sz[31:1]} : wa;
	endfunction

	typedef enum logic [4:0] { S_INIT, S_INITW, S_INIT2, S_INIT3, S_IDLE, S_RD, S_RDW, S_RDD, S_FOFS, S_FILE, S_ADJ, S_DMA, S_DMARD, S_DMAIN,
	                           S_DMASEL, S_DMADEC, S_DMAWR, S_DMAZ, S_DONE } st_t;
	st_t st;
	logic [31:0] wa;                    // the word asked for (S_RD)
	logic [15:0] wget;                  // its raw value
	logic [1:0]  rwhy;                  // why: 0 mpr_offset low, 1 high, 2 file record low, 3 high
	logic        rdec;                  // the read is to be decrypted
	logic [31:0] dtmp;
	logic [1:0]  recalc;                // the mode a write asked for: 0 EPR, 1 MPR record, 2 MPR file
	logic        pio;                   // the read is a PIO read (answered with the raw word)
	logic        req_p, gd_p;           // a register access or a DMA start that came while busy

	// the DMA
	logic [31:0] d_dst;                 // main RAM byte address
	logic [31:0] d_left;                // bytes still to write
	logic [5:0]  d_chunk;               // data bytes in this 32-byte chunk (even; the rest zeros)
	logic [63:0] d_in;                  // the image's beat being decrypted
	logic [1:0]  d_p;                   // the next word in it
	logic [63:0] d_acc;                 // the decrypted words of a beat to write, the newest on top
	logic [3:0]  d_i;                   // the chunk's next word
	logic [1:0]  d_wb;                  // S_DMAZ: beats written
	logic [31:0] adj_o, adj_l;          // S_ADJ: the DMA offset and limit before the bank's adjustment

	// One decryption for the header's and a file record's words, its word and word address chosen by the state, and one
	// for the DMA's (2026-12-05: written into five places, it was five copies, most of this block's 1,100 ALMs; with the
	// DMA's in the shared one too, the state's mux before the decryption put the DMA's chunk writes 0.17 ns over the
	// system clock in the whole design). The decryption uses the address's low 16 bits only.
	wire  [15:0] rd_w = (wa[1:0] == 2'd0) ? m_rdata[15:0] : (wa[1:0] == 2'd1) ? m_rdata[31:16] :
	                    (wa[1:0] == 2'd2) ? m_rdata[47:32] : m_rdata[63:48];   // S_RDW: the word asked for
	wire  [15:0] dd_c = (d_p == 2'd0) ? d_in[15:0] : (d_p == 2'd1) ? d_in[31:16] :      // S_DMASEL: the beat's word
	                    (d_p == 2'd2) ? d_in[47:32] : d_in[63:48];
	// One decryption (2026-12-12; two before, the registers' and the DMA's): every word decrypted is put in dq_c with
	// its word address in dq_a, and is decrypted (dec_d) the clock after: S_DMADEC's, a clock behind the word's choice
	// (S_DMASEL); the registers' words (mpr_offset at reset, a file's record) in S_INIT2 / S_INIT3 / S_RDD.
	logic [15:0] dq_c, dq_a;             // the chosen word and its word address
	logic [3:0]  dq_i;                   // its place in the chunk
	logic        dq_z;                   // it is past the chunk's data (a zero)
	wire  [15:0] dec_d = decrypt(dq_c, {16'd0, dq_a}, key);

	// recalc_dma_offset for EPR and MPR_RECORD (the file case comes from S_FILE)
	function automatic logic [63:0] bank_adj(input logic [31:0] off, input logic [31:0] lim);
		logic [31:0] o, l, bb;
		o = off; l = lim;
		if (o >= mpr_offset)
		begin
			bb = {3'd0, mpr_bank, 27'd0};
			o = o + bb;
			l = (l + bb < rom_size) ? l + bb : rom_size;
		end
		return {o, l};
	endfunction

	wire rd_take = m_rd && !m_busy;
	wire wr_take = m_we && !m_busy;
	logic [25:0] rd_addr;
	logic [2:0]  rd_len;

	always_comb
	begin
		m_rd = 1'b0; m_we = 1'b0; m_addr = rd_addr; m_burst = {5'd0, rd_len}; m_wdata = '0; m_be = 8'hFF;
		case (st)
			S_INIT, S_RD, S_DMARD: m_rd = !rst;          // (S_INIT is held in reset: no request until it ends)
			S_DMAWR:                                     // the chunk's beat dq_i[3:2]
			begin
				m_we = 1'b1;
				m_addr = MAIN_BASE + {5'd0, d_dst[23:5], dq_i[3:2]};
				m_burst = 8'd1;
				m_wdata = d_acc;
			end
			S_DMAZ:
			begin
				m_we = 1'b1;
				m_addr = MAIN_BASE + {5'd0, d_dst[23:3]};
				m_burst = 8'd4;
			end
			default: ;
		endcase
	end

	always_ff @(posedge clk)
	begin
		r_ack <= 1'b0;
		gd_done <= 1'b0;
		if (r_req) req_p <= 1'b1;
		if (gd_start) gd_p <= 1'b1;
		case (st)
			S_INIT:                                     // mpr_offset: the decrypted longword at byte 0x58
			begin
				wa <= 32'h2C; rwhy <= 2'd0; rdec <= 1'b1; pio <= 1'b0;
				rd_addr <= CART_BASE + 26'h0B; rd_len <= 3'd1;
				if (rd_take) st <= S_INITW;
			end
			S_INITW:                                    // its low word now, the high one the clock after
				if (m_rvalid)
				begin
					dq_c <= rd_w; dq_a <= wa[15:0];     // (word 0x2C: the beat's low word)
					dtmp[31:16] <= m_rdata[31:16];
					st <= S_INIT2;
				end
			S_INIT2:
			begin
				mpr_offset[15:0] <= dec_d;
				dq_c <= dtmp[31:16]; dq_a <= 16'h2D;
				st <= S_INIT3;
			end
			S_INIT3:
			begin
				mpr_offset[31:16] <= dec_d;
				st <= S_IDLE;
			end
			S_IDLE:
				if (r_req || req_p)
				begin
					req_p <= 1'b0;
					if (r_we)
					begin
						case (r_addr[7:2])
							6'h00: begin epr_offset[15:0] <= r_wdata; recalc <= 2'd0; end
							6'h01: begin epr_offset[31:16] <= r_wdata; recalc <= 2'd0; end
							6'h03: begin mpr_record_index <= r_wdata; recalc <= 2'd1; end
							6'h04: begin mpr_first_file_index <= r_wdata; recalc <= 2'd2; end
							6'h05: begin mpr_file_offset[15:0] <= r_wdata; recalc <= 2'd2; end
							6'h06: begin mpr_file_offset[31:16] <= r_wdata; recalc <= 2'd2; end
							6'h20: begin if (epr_offset == 32'h007F_FFFF) mpr_bank <= r_wdata[1:0]; recalc <= 2'd3; end
							default: recalc <= 2'd3;
						endcase
						st <= S_FILE;                   // the recalculation (or nothing), then the answer
					end
					else if (r_addr[7:2] == 6'h20)
					begin
						// PIO read: the raw word at the EPR offset (+ the bank in the MPR area)
						logic [31:0] ro;
						ro = {6'd0, epr_offset[25:0]};
						if (ro >= {1'b0, mpr_offset[31:1]}) ro = ro + {4'd0, mpr_bank, 26'd0};
						wa <= ro; pio <= 1'b1; rdec <= 1'b0;
						rd_addr <= CART_BASE + ro[28:2]; rd_len <= 3'd1;
						if ({ro[30:0], 1'b0} >= rom_size)
						begin
							r_rdata <= 32'd0; r_ack <= 1'b1;
						end
						else
							st <= S_RD;
					end
					else
					begin
						r_rdata <= 32'h0000_FFFF; r_ack <= 1'b1;
					end
				end
				else if (gd_start || gd_p)
				begin
					gd_p <= 1'b0;
					d_dst <= {gdstar[31:5], 5'd0};
					d_left <= {gdlen[31:5] + {26'd0, |gdlen[4:0]}, 5'd0};
					st <= S_DMA;
				end
			S_RD:
				if (rd_take) st <= S_RDW;
			S_RDW:
				if (m_rvalid)
				begin
					if (pio)
					begin
						r_rdata <= {16'd0, rd_w}; r_ack <= 1'b1;
						st <= S_IDLE;
					end
					else
					begin
						dq_c <= rd_w; dq_a <= wa[15:0];
						st <= S_RDD;
					end
				end
			S_RDD:
				begin
					logic [31:0] wn;
					begin
						// the first file's record: two decrypted words
						if (rwhy == 2'd2)
						begin
							dtmp[15:0] <= dec_d;
							wn = wrapw(wa + 32'd1, rom_size);
							wa <= wn;
							rd_addr <= CART_BASE + wn[28:2];
							rwhy <= 2'd3;
							st <= S_RD;
						end
						else
						begin
							dtmp[31:16] <= dec_d;           // the record's second word; its sum the clock after (S_FOFS)
							st <= S_FOFS;
						end
					end
				end
			S_FOFS:
			begin
				logic [31:0] o;
				o = mpr_offset + dtmp + {mpr_file_offset[30:0], 1'b0};
				adj_o <= {5'd0, o[26:0]};
				adj_l <= (rom_size < 32'h0800_0000) ? rom_size : 32'h0800_0000;
				st <= S_ADJ;
			end
			// the DMA's offset and limit, adjusted for the bank (one bank_adj for the three recalculations), and the answer
			S_ADJ:
			begin
				{dma_offset, dma_limit} <= bank_adj(adj_o, adj_l);
				r_ack <= 1'b1;
				st <= S_IDLE;
			end
			S_FILE:
				case (recalc)
					2'd0: begin adj_o <= {epr_offset[30:0], 1'b0}; adj_l <= mpr_offset; st <= S_ADJ; end
					2'd1: begin adj_o <= mpr_offset + {10'd0, mpr_record_index, 6'd0};
					          adj_l <= (rom_size < 32'h0800_0000) ? rom_size : 32'h0800_0000; st <= S_ADJ; end
					2'd2:
					begin
						logic [31:0] fo;
						fo = ({3'd0, mpr_bank, 27'd0} + mpr_offset + {10'd0, mpr_first_file_index, 6'd0} + 32'd8) >> 1;
						fo = wrapw(fo, rom_size);
						wa <= fo; rwhy <= 2'd2; rdec <= 1'b1; pio <= 1'b0;
						rd_addr <= CART_BASE + fo[28:2]; rd_len <= 3'd1;
						st <= S_RD;
					end
					default: begin r_ack <= 1'b1; st <= S_IDLE; end
				endcase
			S_DMA:                                      // the next chunk: 32 bytes, d_chunk of them data, the rest zeros
				if (d_left == 32'd0)
					st <= S_DONE;
				else
				begin
					logic [31:0] rem;
					rem = dma_limit - dma_offset;
					d_chunk <= (rem < 32'd32) ? {1'b0, rem[4:1], 1'b0} : 6'd32;
					d_wb <= 2'd0;
					if (rem < 32'd2)
						st <= S_DMAZ;
					else
					begin
						// the words dma_offset/2 .. +15, from the 64-bit beat holding the first, a beat at a time
						rd_addr <= CART_BASE + dma_offset[28:3];
						rd_len <= 3'd1;
						d_p <= dma_offset[2:1];
						d_i <= 4'd0;
						st <= S_DMARD;
					end
				end
			S_DMARD:
				if (rd_take) st <= S_DMAIN;
			S_DMAIN:
				if (m_rvalid)
				begin
					d_in <= m_rdata;
					rd_addr <= rd_addr + 26'd1;
					st <= S_DMASEL;
				end
			// word i of the chunk is word (dma_offset/2 + i) of the image, chosen (dd_c) in one clock and decrypted onto
			// the top of d_acc in the next (dec_d); the fourth makes a beat to write
			S_DMASEL:
			begin
				dq_c <= dd_c; dq_a <= dma_offset[16:1] + 16'(d_i); dq_i <= d_i;
				dq_z <= !(6'({d_i, 1'b0}) < d_chunk);
				d_i <= d_i + 4'd1;
				d_p <= d_p + 2'd1;
				st <= S_DMADEC;
			end
			S_DMADEC:
			begin
				d_acc <= {dq_z ? 16'd0 : dec_d, d_acc[63:16]};
				st <= (dq_i[1:0] == 2'd3) ? S_DMAWR : (d_p == 2'd0) ? S_DMARD : S_DMASEL;
			end
			S_DMAWR:
				if (wr_take)
				begin
					if (dq_i == 4'd15)
					begin
						dma_offset <= dma_offset + {26'd0, d_chunk};
						d_dst <= d_dst + 32'd32;
						d_left <= d_left - 32'd32;
						st <= S_DMA;
					end
					else
						st <= (d_p == 2'd0) ? S_DMARD : S_DMASEL;
				end
			S_DMAZ:
				if (wr_take)
				begin
					d_wb <= d_wb + 2'd1;
					if (d_wb == 2'd3)
					begin
						d_dst <= d_dst + 32'd32;
						d_left <= d_left - 32'd32;
						st <= S_DMA;
					end
				end
			S_DONE:
			begin
				gd_done <= 1'b1;
				st <= S_IDLE;
			end
			default: st <= S_IDLE;
		endcase
		if (rst)
		begin
			st <= S_INIT;
			req_p <= 1'b0; gd_p <= 1'b0;
			epr_offset <= '0; mpr_record_index <= '0; mpr_first_file_index <= '0; mpr_file_offset <= '0;
			mpr_bank <= '0; dma_offset <= '0; dma_limit <= '0;
		end
	end
endmodule
`default_nettype wire
