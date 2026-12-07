// =============================================================================
// lane_arbiter.sv  -  N-to-1 blocking arbiter (one outstanding request)
//   FIXED_PRIO = 1 : requester 0 always wins ties (e.g. core lane over neural)
//   FIXED_PRIO = 0 : round-robin (fair; used between cores at L3)
// Once a request is granted it runs to completion (non-preemptive), so a
// latency-sensitive lane can wait behind one in-flight request of the other.
// =============================================================================
module lane_arbiter #(
  parameter int N          = 2,
  parameter bit FIXED_PRIO = 1'b1
)(
  input  logic            clk,
  input  logic            rst_n,

  input  logic [N-1:0]    s_valid,
  input  logic [N-1:0]    s_we,
  input  logic [N*32-1:0] s_addr,
  input  logic [N*32-1:0] s_wdata,
  input  logic [N*4-1:0]  s_wstrb,
  output logic [N-1:0]    s_rvalid,
  output logic [31:0]     s_rdata,       // shared bus, qualified by s_rvalid

  output logic            m_valid,
  output logic            m_we,
  output logic [31:0]     m_addr,
  output logic [31:0]     m_wdata,
  output logic [3:0]      m_wstrb,
  input  logic            m_rvalid,
  input  logic [31:0]     m_rdata
);

  localparam int GW = (N > 1) ? $clog2(N) : 1;

  logic          busy;
  logic [GW-1:0] gnt;
  logic [GW-1:0] rr;
  logic          cand_v;
  logic [GW-1:0] cand;
  int            ii;

  always_comb begin
    cand_v = 1'b0;
    cand   = '0;
    ii     = 0;
    if (FIXED_PRIO) begin
      for (int i = N - 1; i >= 0; i--)
        if (s_valid[i]) begin
          cand_v = 1'b1;
          ii     = i;
          cand   = ii[GW-1:0];
        end
    end else begin
      for (int k = N - 1; k >= 0; k--) begin
        ii = (int'(rr) + k) % N;
        if (s_valid[ii]) begin
          cand_v = 1'b1;
          cand   = ii[GW-1:0];
        end
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy <= 1'b0;
      gnt  <= '0;
      rr   <= '0;
    end else if (!busy) begin
      if (cand_v) begin
        busy <= 1'b1;
        gnt  <= cand;
      end
    end else if (m_rvalid) begin
      busy <= 1'b0;
      rr   <= (int'(gnt) == N - 1) ? '0 : gnt + 1'b1;
    end
  end

  assign m_valid = busy;
  assign m_we    = s_we[gnt];
  assign m_addr  = s_addr [gnt*32 +: 32];
  assign m_wdata = s_wdata[gnt*32 +: 32];
  assign m_wstrb = s_wstrb[gnt*4  +: 4];

  always_comb begin
    s_rvalid = '0;
    if (busy && m_rvalid) s_rvalid[gnt] = 1'b1;
  end
  assign s_rdata = m_rdata;

endmodule

