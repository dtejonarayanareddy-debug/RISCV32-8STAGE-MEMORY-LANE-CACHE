// Ideal L1-I: 1-cycle registered read (IF1 -> IF2). Loaded by the testbench.
module imem_rom #(parameter int WORDS = 1024)(
  input  logic        clk,
  input  logic        en,
  input  logic [31:0] addr,
  output logic [31:0] q
);
  logic [31:0] mem [0:WORDS-1];
  integer j;
  initial for (j=0;j<WORDS;j=j+1) mem[j] = 32'h0000_0013; // nop
  always_ff @(posedge clk) if (en) q <= mem[addr[2 +: $clog2(WORDS)]];
endmodule
