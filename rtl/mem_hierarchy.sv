// =============================================================================
// mem_hierarchy.sv  -  top level of the memory-lane hierarchy
//
//   per core :  L1-C | L1-N  ->  lane arbiter  ->  private L2
//   shared   :  core arbiter (round-robin)  ->  shared L3  ->  DRAM port
//
// NOTE (scope of Review-2): no cache coherence between cores. Cores must use
// disjoint data or software flush/ownership rules. See report, Section 7.
// =============================================================================
module mem_hierarchy #(
  parameter int NUM_CORES = 4,
  parameter int L1C_SETS = 32,  parameter int L1C_WAYS = 2, parameter int L1C_WPL = 4,
  parameter int L1N_SETS = 2,   parameter int L1N_WAYS = 1, parameter int L1N_WPL = 8,
  parameter int L2_SETS  = 64,  parameter int L2_WAYS  = 2, parameter int L2_WPL  = 8,
  parameter int L3_SETS  = 128, parameter int L3_WAYS  = 2, parameter int L3_WPL  = 8,
  parameter bit LANE_FIXED_PRIO = 1'b1
)(
  input  logic                    clk,
  input  logic                    rst_n,
  input  logic [NUM_CORES-1:0]    flush_n_i,

  // per-core L2 size configuration
  input  logic [NUM_CORES-1:0]    l2_cfg_req,
  input  logic [NUM_CORES*2-1:0]  l2_cfg_shift,
  output logic [NUM_CORES-1:0]    l2_cfg_done,
  output logic [NUM_CORES*2-1:0]  l2_shift_o,

  // core-lane ports, one per core
  input  logic [NUM_CORES-1:0]    c_valid,
  input  logic [NUM_CORES-1:0]    c_we,
  input  logic [NUM_CORES*32-1:0] c_addr,
  input  logic [NUM_CORES*32-1:0] c_wdata,
  input  logic [NUM_CORES*4-1:0]  c_wstrb,
  output logic [NUM_CORES-1:0]    c_rvalid,
  output logic [NUM_CORES*32-1:0] c_rdata,

  // neural-lane ports, one per core
  input  logic [NUM_CORES-1:0]    n_valid,
  input  logic [NUM_CORES-1:0]    n_we,
  input  logic [NUM_CORES*32-1:0] n_addr,
  input  logic [NUM_CORES*32-1:0] n_wdata,
  input  logic [NUM_CORES*4-1:0]  n_wstrb,
  output logic [NUM_CORES-1:0]    n_rvalid,
  output logic [NUM_CORES*32-1:0] n_rdata,

  // DRAM / external memory port
  output logic        d_valid,
  output logic        d_we,
  output logic [31:0] d_addr,
  output logic [31:0] d_wdata,
  output logic [3:0]  d_wstrb,
  input  logic        d_rvalid,
  input  logic [31:0] d_rdata,

  // research counters (per core, flattened) + shared L3
  output logic [NUM_CORES*32-1:0] stat_l1c_hits, stat_l1c_misses,
  output logic [NUM_CORES*32-1:0] stat_l1n_hits, stat_l1n_misses,
  output logic [NUM_CORES*32-1:0] stat_l2_hits,  stat_l2_misses,
  output logic [31:0]             stat_l3_hits,  stat_l3_misses,
  output logic [NUM_CORES*32-1:0] stat_l1c_acc, stat_l1n_acc, stat_l2_acc,
  output logic [31:0]             stat_l3_acc
);

  // L2 -> core arbiter wiring
  logic [NUM_CORES-1:0]    k_valid, k_we, k_rvalid;
  logic [NUM_CORES*32-1:0] k_addr, k_wdata;
  logic [NUM_CORES*4-1:0]  k_wstrb;
  logic [31:0]             k_rdata;

  for (genvar i = 0; i < NUM_CORES; i++) begin : g_core
    core_mem_subsystem #(
      .L1C_SETS(L1C_SETS), .L1C_WAYS(L1C_WAYS), .L1C_WPL(L1C_WPL),
      .L1N_SETS(L1N_SETS), .L1N_WAYS(L1N_WAYS), .L1N_WPL(L1N_WPL),
      .L2_SETS(L2_SETS),   .L2_WAYS(L2_WAYS),   .L2_WPL(L2_WPL),
      .LANE_FIXED_PRIO(LANE_FIXED_PRIO)
    ) u_core_mem (
      .clk(clk), .rst_n(rst_n), .flush_n_i(flush_n_i[i]),
      .l2_cfg_req(l2_cfg_req[i]), .l2_cfg_shift(l2_cfg_shift[i*2 +: 2]),
      .l2_cfg_done(l2_cfg_done[i]), .l2_shift_o(l2_shift_o[i*2 +: 2]),
      .c_valid(c_valid[i]), .c_we(c_we[i]), .c_addr(c_addr[i*32 +: 32]),
      .c_wdata(c_wdata[i*32 +: 32]), .c_wstrb(c_wstrb[i*4 +: 4]),
      .c_rvalid(c_rvalid[i]), .c_rdata(c_rdata[i*32 +: 32]),
      .n_valid(n_valid[i]), .n_we(n_we[i]), .n_addr(n_addr[i*32 +: 32]),
      .n_wdata(n_wdata[i*32 +: 32]), .n_wstrb(n_wstrb[i*4 +: 4]),
      .n_rvalid(n_rvalid[i]), .n_rdata(n_rdata[i*32 +: 32]),
      .m_valid(k_valid[i]), .m_we(k_we[i]), .m_addr(k_addr[i*32 +: 32]),
      .m_wdata(k_wdata[i*32 +: 32]), .m_wstrb(k_wstrb[i*4 +: 4]),
      .m_rvalid(k_rvalid[i]), .m_rdata(k_rdata),
      .stat_l1c_hits(stat_l1c_hits[i*32 +: 32]),     .stat_l1c_misses(stat_l1c_misses[i*32 +: 32]),
      .stat_l1n_hits(stat_l1n_hits[i*32 +: 32]),     .stat_l1n_misses(stat_l1n_misses[i*32 +: 32]),
      .stat_l2_hits(stat_l2_hits[i*32 +: 32]),       .stat_l2_misses(stat_l2_misses[i*32 +: 32]),
      .stat_l1c_acc(stat_l1c_acc[i*32 +: 32]), .stat_l1n_acc(stat_l1n_acc[i*32 +: 32]),
      .stat_l2_acc(stat_l2_acc[i*32 +: 32])
    );
  end

  // core arbiter -> shared L3
  logic        l3_valid, l3_we, l3_rvalid;
  logic [31:0] l3_addr, l3_wdata, l3_rdata;
  logic [3:0]  l3_wstrb;

  lane_arbiter #(.N(NUM_CORES), .FIXED_PRIO(1'b0)) u_core_arb (
    .clk(clk), .rst_n(rst_n),
    .s_valid(k_valid), .s_we(k_we), .s_addr(k_addr), .s_wdata(k_wdata), .s_wstrb(k_wstrb),
    .s_rvalid(k_rvalid), .s_rdata(k_rdata),
    .m_valid(l3_valid), .m_we(l3_we), .m_addr(l3_addr), .m_wdata(l3_wdata), .m_wstrb(l3_wstrb),
    .m_rvalid(l3_rvalid), .m_rdata(l3_rdata)
  );

  mem_cache #(.SETS(L3_SETS), .WAYS(L3_WAYS), .WPL(L3_WPL), .WRITE_BACK(1'b1)) u_l3 (
    .clk(clk), .rst_n(rst_n), .flush_i(1'b0),
    .cfg_req(1'b0), .cfg_shift_i(2'd0), .cfg_done(), .cfg_shift_o(),
    .s_valid(l3_valid), .s_we(l3_we), .s_addr(l3_addr), .s_wdata(l3_wdata), .s_wstrb(l3_wstrb),
    .s_rvalid(l3_rvalid), .s_rdata(l3_rdata),
    .m_valid(d_valid), .m_we(d_we), .m_addr(d_addr), .m_wdata(d_wdata), .m_wstrb(d_wstrb),
    .m_rvalid(d_rvalid), .m_rdata(d_rdata),
    .stat_hits(stat_l3_hits), .stat_misses(stat_l3_misses), .stat_acc(stat_l3_acc)
  );

endmodule

