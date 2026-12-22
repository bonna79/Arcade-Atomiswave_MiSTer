// every angle: the new unit against the old, in pairs (sine, cosine), with random gaps, repeats and lone loads
module tb_fsca; logic clk=0; always #5 clk=!clk; logic rst=1;
 logic oreq=0, oack; logic [28:0] oa; logic [31:0] ord; fsca_unit o(.clk,.rst,.req(oreq),.addr(oa),.ack(oack),.rdata(ord));
 logic req=0,busy,valid,take=0; logic [15:0] i; logic [31:0] rd; sh4_fsca n(.clk,.rst_n(!rst),.req,.i,.busy,.valid,.rdata(rd),.take);
 logic [31:0] ref_ [0:65535]; int bad=0, cnt=0, lat, l1max=0,l1min=99,l2max=0,l2min=99;
 task ld(input [15:0] a, input int gap, input int hold, output int l);
  repeat(gap) @(negedge clk); i=a; req=1; if (busy) begin bad++; $display("busy"); end @(negedge clk); req=0; i=$random; l=1;
  while(!valid) begin @(negedge clk); l++; if (l>40) begin $display("HANG %h",a); $finish; end end
  repeat(hold) begin if (!valid || rd!==ref_[a]) bad++; @(negedge clk); end
  if (rd!==ref_[a] || !busy) begin bad++; if (bad<10) $display("bad %h %h %h",a,rd,ref_[a]); end
  take=1; @(negedge clk); take=0; cnt++; if (valid) bad++;
 endtask
 logic [15:0] a, p; int k;
 initial begin repeat(4) @(negedge clk); rst=0;
  for(int x=0;x<65536;x++) begin oa=29'h18000000+x*4; oreq=1; @(negedge clk); oreq=0; while(!oack) @(negedge clk); ref_[x]=ord; end
  ld(16'h4000,0,0,lat);        // a lone cosine first
  for(int x=0;x<65536;x++) begin ld(x,0,0,lat); if(lat>l1max)l1max=lat; if(lat<l1min)l1min=lat; ld(x+16'h4000,1,0,lat); if(lat>l2max)l2max=lat; if(lat<l2min)l2min=lat; end
  p=0; for(int x=0;x<400000;x++) begin k=$urandom%8; a = k<3 ? p+16'h4000 : k==3 ? p : k==4 ? p+16'h8000 : k==5 ? p+1 : $urandom; ld(a,$urandom%3 ? 0 : $urandom%14,$urandom%4 ? 0:$urandom%5,lat); p=a; end
  $display("%s: loads %0d bad %0d first %0d..%0d second %0d..%0d",bad == 0 ? "PASS" : "FAIL",cnt,bad,l1min,l1max,l2min,l2max); $finish; end
endmodule
