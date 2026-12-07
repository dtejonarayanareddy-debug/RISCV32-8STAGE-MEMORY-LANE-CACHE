// =============================================================================
// core_mem_subsystem.sv  -  everything one core sees below its pipeline
//
//   core pipeline MEM stage
//        |-- core lane   --> L1-C (write-through, 2-way) ---\
//        |                                                 arbiter --> L2 (write-back) --> L3
//        '-- neural lane --> L1-N (write-through, buffer) --/
//
// The two lanes are separate at L1 so a long neural stream cannot evict the
// core's working set. They meet at L2, where the arbiter gives the core lane
// priority (LANE_FIXED_PRIO = 1).
// =============================================================================
module core_mem_subsystem #(
  parameter int L1C_SETS = 32, parameter int L1C_WAYS = 2, parameter int L1C_WPL = 4,
  parameter int L1N_SETS = 2,  parameter int L1N_WAYS = 1, parameter int L1N_WPL = 8,
  parameter int L2_SETS  = 64, parameter int L2_WAYS  = 2, parameter int L2_WPL  = 8,
  parameter bit LANE_FIXED_PRIO = 1'b1
)(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        flush_n_i,     // invalidate neural-lane L1 (software/CSR driven)

  // L2 size configuration (task dependent)
  input  logic        l2_cfg_req,
  input  logic [1:0]  l2_cfg_shift,
  output logic        l2_cfg_done,
  output logic [1:0]  l2_shift_o,

  // core lane (from pipeline)
  input  logic        c_valid, c_we,
  input  logic [31:0] c_addr, c_wdata,
  input  logic [3:0]  c_wstrb,
  output logic        c_rvalid,
  output logic [31:0] c_rdata,

  // neural lane (from pipeline / neural address range)
  input  logic        n_valid, n_we,
  input  logic [31:0] n_addr, n_wdata,
  input  logic [3:0]  n_wstrb,
  output logic        n_rvalid,
  output logic [31:0] n_rdata,

  // toward L3
  output logic        m_valid, m_we,
  output logic [31:0] m_addr, m_wdata,
  output logic [3:0]  m_wstrb,
  input  logic        m_rvalid,
  input  logic [31:0] m_rdata,

  // research counters
  output logic [31:0] stat_l1c_hits, stat_l1c_misses,
  output logic [31:0] stat_l1n_hits, stat_l1n_misses,
  output logic [31:0] stat_l2_hits,  stat_l2_misses,
  output logic [31:0] stat_l1c_acc, stat_l1n_acc, stat_l2_acc
);

  logic [31:0] arb_rdata;      // read-data bus shared by both lanes (qualified by rvalid)

  // ---------------- L1 core lane ----------------
  logic        c1_valid, c1_we, c1_rvalid;
  logic [31:0] c1_addr, c1_wdata;
  logic [3:0]  c1_wstrb;

  mem_cache #(.SETS(L1C_SETS), .WAYS(L1C_WAYS), .WPL(L1C_WPL), .WRITE_BACK(1'b0)) u_l1c (
    .clk(clk), .rst_n(rst_n), .flush_i(1'b0),
    .cfg_req(1'b0), .cfg_shift_i(2'd0), .cfg_done(), .cfg_shift_o(),
    .s_valid(c_valid), .s_we(c_we), .s_addr(c_addr), .s_wdata(c_wdata), .s_wstrb(c_wstrb),
    .s_rvalid(c_rvalid), .s_rdata(c_rdata),
    .m_valid(c1_valid), .m_we(c1_we), .m_addr(c1_addr), .m_wdata(c1_wdata), .m_wstrb(c1_wstrb),
    .m_rvalid(c1_rvalid), .m_rdata(arb_rdata),
    .stat_hits(stat_l1c_hits), .stat_misses(stat_l1c_misses), .stat_acc(stat_l1c_acc)
  );

  // ---------------- L1 neural lane ----------------
  logic        n1_valid, n1_we, n1_rvalid;
  logic [31:0] n1_addr, n1_wdata;
  logic [3:0]  n1_wstrb;

  mem_cache #(.SETS(L1N_SETS), .WAYS(L1N_WAYS), .WPL(L1N_WPL), .WRITE_BACK(1'b0)) u_l1n (
    .clk(clk), .rst_n(rst_n), .flush_i(flush_n_i),
    .cfg_req(1'b0), .cfg_shift_i(2'd0), .cfg_done(), .cfg_shift_o(),
    .s_valid(n_valid), .s_we(n_we), .s_addr(n_addr), .s_wdata(n_wdata), .s_wstrb(n_wstrb),
    .s_rvalid(n_rvalid), .s_rdata(n_rdata),
    .m_valid(n1_valid), .m_we(n1_we), .m_addr(n1_addr), .m_wdata(n1_wdata), .m_wstrb(n1_wstrb),
    .m_rvalid(n1_rvalid), .m_rdata(arb_rdata),
    .stat_hits(stat_l1n_hits), .stat_misses(stat_l1n_misses), .stat_acc(stat_l1n_acc)
  );

  // ---------------- lane arbiter (index 0 = core lane) ----------------
  logic        l2_valid, l2_we, l2_rvalid;
  logic [31:0] l2_addr, l2_wdata, l2_rdata;
  logic [3:0]  l2_wstrb;
  logic [1:0]  arb_rvalid;

  lane_arbiter #(.N(2), .FIXED_PRIO(LANE_FIXED_PRIO)) u_arb (
    .clk(clk), .rst_n(rst_n),
    .s_valid({n1_valid, c1_valid}),
    .s_we({n1_we, c1_we}),
    .s_addr({n1_addr, c1_addr}),
    .s_wdata({n1_wdata, c1_wdata}),
    .s_wstrb({n1_wstrb, c1_wstrb}),
    .s_rvalid(arb_rvalid),
    .s_rdata(arb_rdata),
    .m_valid(l2_valid), .m_we(l2_we), .m_addr(l2_addr), .m_wdata(l2_wdata), .m_wstrb(l2_wstrb),
    .m_rvalid(l2_rvalid), .m_rdata(l2_rdata)
  );
  assign c1_rvalid = arb_rvalid[0];
  assign n1_rvalid = arb_rvalid[1];

  // ---------------- private L2 (unified, write-back) ----------------
  mem_cache #(.SETS(L2_SETS), .WAYS(L2_WAYS), .WPL(L2_WPL), .WRITE_BACK(1'b1)) u_l2 (
    .clk(clk), .rst_n(rst_n), .flush_i(1'b0),
    .cfg_req(l2_cfg_req), .cfg_shift_i(l2_cfg_shift), .cfg_done(l2_cfg_done), .cfg_shift_o(l2_shift_o),
    .s_valid(l2_valid), .s_we(l2_we), .s_addr(l2_addr), .s_wdata(l2_wdata), .s_wstrb(l2_wstrb),
    .s_rvalid(l2_rvalid), .s_rdata(l2_rdata),
    .m_valid(m_valid), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_wstrb(m_wstrb),
    .m_rvalid(m_rvalid), .m_rdata(m_rdata),
    .stat_hits(stat_l2_hits), .stat_misses(stat_l2_misses), .stat_acc(stat_l2_acc)
  );

endmodule

