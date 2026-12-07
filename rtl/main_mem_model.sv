
// Behavioural DRAM: 256 KB, fixed latency, same hold-until-rvalid protocol.
// Counts word transfers (used by the energy model).

module main_mem_model #(parameter int LATENCY = 12)(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        valid,
  input  logic        we,
  input  logic [31:0] addr,
  input  logic [31:0] wdata,
  input  logic [3:0]  wstrb,
  output logic        rvalid,
  output logic [31:0] rdata,
  output logic [31:0] stat_rd, stat_wr
);

  logic [31:0] mem [0:65535];

  integer j;
  initial begin
    for (j = 0; j < 65536; j = j + 1)
      mem[j] = 32'd0;
  end

  int cnt;
  logic busy;

  // Regular always block allows the memory array to be
  // initialized separately and written during simulation.
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cnt     <= 0;
      busy    <= 0;
      rvalid  <= 0;
      rdata   <= 0;
      stat_rd <= 0;
      stat_wr <= 0;
    end else begin
      rvalid <= 1'b0;

      if (valid && !busy && !rvalid) begin
        busy <= 1;
        cnt  <= 1;
      end else if (busy) begin
        if (cnt >= LATENCY) begin
          busy   <= 0;
          rvalid <= 1;

          if (we) begin
            for (int b = 0; b < 4; b++) begin
              if (wstrb[b])
                mem[addr[17:2]][8*b +: 8] <= wdata[8*b +: 8];
            end
            stat_wr <= stat_wr + 1;
          end else begin
            rdata   <= mem[addr[17:2]];
            stat_rd <= stat_rd + 1;
          end
        end else begin
          cnt <= cnt + 1;
        end
      end
    end
  end

endmodule

