// =============================================================================
// soc_top.sv - 8-stage core + memory-lane hierarchy + DRAM model
//
// Address map (data side)
//   0x0001_0000 ..  core region   -> core lane  (L1-C)
//   0x0002_0000 ..  neural window -> neural lane (L1-N)   [addr bit 17]
//   0x0004_0000     L2_CFG register (store: wdata[1:0] = L2 shift) [addr bit 18]
// lane_en = 0  : baseline, neural-window traffic is sent through the core lane.
// =============================================================================
module soc_top #(
  parameter int DRAM_LAT = 12
)(
  input  logic clk,
  input  logic rst_n,
  input  logic lane_en,
  output logic halted,
  output logic [31:0] perf_cycles, perf_retired, perf_loaduse, perf_flush, perf_memstall,
  output logic [31:0] st_l1c_h, st_l1c_m, st_l1n_h, st_l1n_m, st_l2_h, st_l2_m, st_l3_h, st_l3_m,
  output logic [31:0] st_l1c_a, st_l1n_a, st_l2_a, st_l3_a, st_dram_rd, st_dram_wr,
  output logic [1:0]  l2_shift_o
);
  logic [31:0] imem_addr, imem_q; logic imem_en;
  logic dv, dwe; logic [31:0] da, dw; logic [3:0] ds; logic drv; logic [31:0] drd;

  rv32_core8 u_core(.clk, .rst_n, .imem_addr, .imem_en, .imem_rdata(imem_q),
    .dmem_valid(dv), .dmem_we(dwe), .dmem_addr(da), .dmem_wdata(dw), .dmem_wstrb(ds),
    .dmem_rvalid(drv), .dmem_rdata(drd), .halted,
    .perf_cycles, .perf_retired, .perf_loaduse, .perf_flush, .perf_memstall);
  imem_rom #(.WORDS(1024)) u_imem(.clk, .en(imem_en), .addr(imem_addr), .q(imem_q));

  // ---------------- lane / config decode ----------------
  wire is_cfg = da[18];
  wire is_neu = lane_en && da[17] && !da[18];
  wire is_cor = !is_cfg && !is_neu;

  // config register handshake
  logic [1:0] cfg_st; logic cfg_req_r; logic [1:0] cfg_sh_r; logic cfg_done; logic cfg_rv;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin cfg_st<=0; cfg_req_r<=0; cfg_sh_r<=0; cfg_rv<=0; end
    else begin
      cfg_req_r <= 0; cfg_rv <= 0;
      case (cfg_st)
        0: if (dv && is_cfg) begin cfg_req_r<=1; cfg_sh_r<=dw[1:0]; cfg_st<=1; end
        1: if (cfg_done) begin cfg_rv<=1; cfg_st<=2; end
        2: cfg_st<=0;
      endcase
    end
  end

  logic c_rv, n_rv; logic [31:0] c_rd, n_rd;
  assign drv = (cfg_rv) | c_rv | n_rv;
  assign drd = n_rv ? n_rd : c_rd;

  logic d_v, d_we; logic [31:0] d_a, d_w, d_rd; logic [3:0] d_s; logic d_rv;
  logic [31:0] a1c,a1n,a2,a3, h1c,m1c,h1n,m1n,h2,m2,h3,m3;

  mem_hierarchy #(.NUM_CORES(1)) u_mem (
    .clk, .rst_n, .flush_n_i(1'b0),
    .l2_cfg_req(cfg_req_r), .l2_cfg_shift(cfg_sh_r), .l2_cfg_done(cfg_done), .l2_shift_o(l2_shift_o),
    .c_valid(dv && is_cor), .c_we(dwe), .c_addr(da), .c_wdata(dw), .c_wstrb(ds),
    .c_rvalid(c_rv), .c_rdata(c_rd),
    .n_valid(dv && is_neu), .n_we(dwe), .n_addr(da), .n_wdata(dw), .n_wstrb(ds),
    .n_rvalid(n_rv), .n_rdata(n_rd),
    .d_valid(d_v), .d_we(d_we), .d_addr(d_a), .d_wdata(d_w), .d_wstrb(d_s),
    .d_rvalid(d_rv), .d_rdata(d_rd),
    .stat_l1c_hits(h1c), .stat_l1c_misses(m1c), .stat_l1n_hits(h1n), .stat_l1n_misses(m1n),
    .stat_l2_hits(h2), .stat_l2_misses(m2), .stat_l3_hits(h3), .stat_l3_misses(m3),
    .stat_l1c_acc(a1c), .stat_l1n_acc(a1n), .stat_l2_acc(a2), .stat_l3_acc(a3));

  main_mem_model #(.LATENCY(DRAM_LAT)) u_dram(.clk, .rst_n, .valid(d_v), .we(d_we), .addr(d_a),
    .wdata(d_w), .wstrb(d_s), .rvalid(d_rv), .rdata(d_rd), .stat_rd(st_dram_rd), .stat_wr(st_dram_wr));

  assign {st_l1c_h,st_l1c_m,st_l1n_h,st_l1n_m,st_l2_h,st_l2_m,st_l3_h,st_l3_m} =
         {h1c,m1c,h1n,m1n,h2,m2,h3,m3};
  assign {st_l1c_a,st_l1n_a,st_l2_a,st_l3_a} = {a1c,a1n,a2,a3};
endmodule
