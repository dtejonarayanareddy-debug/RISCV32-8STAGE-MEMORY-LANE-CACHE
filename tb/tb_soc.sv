`timescale 1ns/1ps
// =============================================================================
// tb_soc.sv - self-checking testbench + energy/constraint report
//   Part A : pipeline correctness   (directed hazard program T0, lane on and off)
//   Part B : memory-lane / adaptive-L2 experiment (tasks N and G)
//   Part C : constraint check (power + timing-in-cycles). Fmax/WNS need synthesis.
// Run from the project root.  Optional: +SWDIR=<dir with prog_*.hex>
// =============================================================================
module tb_soc;
  // ------------------- energy model (RELATIVE UNITS, ASSUMED) -------------------
  real K_DYN   = 1.0;     // dynamic energy of one access to a 1 KB array
  real K_LEAK  = 0.02;    // leakage per KB of ACTIVE array per cycle
  real E_DRAM  = 50.0;    // energy of one 32-bit DRAM transfer
  // dynamic access energy scales ~ sqrt(size)  (rule of thumb, CACTI-like trend)
  // ------------------- constraint targets (edit here) -------------------
  real TIMING_MARGIN   = 1.05;  // C3: cycles <= 105 % of best-performing L2 size
  real POWER_TARGET_N  = 0.85;  // C2: neural task energy <= 85 % of baseline
  real HITRATE_TARGET  = 95.0;  // C4: core L1 hit rate under neural load (%)
  // -----------------------------------------------------------------------
  localparam int L1C_B = 1024, L1N_B = 64, L2_B = 4096, L3_B = 8192;
  localparam [31:0] CORE = 32'h10000;

  logic clk = 0, rst_n = 0, lane_en = 1;
  always #5 clk = ~clk;

  wire halted; wire [31:0] p_cyc,p_ret,p_lu,p_fl,p_ms;
  wire [31:0] l1c_h,l1c_m,l1n_h,l1n_m,l2_h,l2_m,l3_h,l3_m,l1c_a,l1n_a,l2_a,l3_a,dr_rd,dr_wr;
  wire [1:0] l2sh;

  soc_top dut(.clk, .rst_n, .lane_en, .halted, .perf_cycles(p_cyc), .perf_retired(p_ret),
    .perf_loaduse(p_lu), .perf_flush(p_fl), .perf_memstall(p_ms),
    .st_l1c_h(l1c_h), .st_l1c_m(l1c_m), .st_l1n_h(l1n_h), .st_l1n_m(l1n_m),
    .st_l2_h(l2_h), .st_l2_m(l2_m), .st_l3_h(l3_h), .st_l3_m(l3_m),
    .st_l1c_a(l1c_a), .st_l1n_a(l1n_a), .st_l2_a(l2_a), .st_l3_a(l3_a),
    .st_dram_rd(dr_rd), .st_dram_wr(dr_wr), .l2_shift_o(l2sh));

  string swdir;
  integer i, errs, fd;
  logic [31:0] exp_regs [0:31];

  // result table
  real   r_chip [0:15], r_cyc [0:15], r_e [0:15], r_hit [0:15], r_edyn [0:15], r_eleak[0:15];
  integer r_ok [0:15], r_ret[0:15], r_lu[0:15], r_fl[0:15], r_ms[0:15];
  integer r_l2m[0:15], r_dram[0:15];
  integer total_fail = 0;

  task automatic run(input string prog, input integer lane, input integer shamt, input integer idx);
    integer t, k, bad; real l2b, edyn, eleak; string f1, f2, f3;
    begin
      rst_n = 0; lane_en = lane[0];
      repeat (4) @(posedge clk);
      for (k=0;k<65536;k=k+1) dut.u_dram.mem[k] = 32'd0;
      for (k=0;k<1024;k=k+1)  dut.u_imem.mem[k] = 32'h0000_0013;
      for (k=0;k<32;k=k+1)    dut.u_core.rf[k]  = 32'd0;
      f1 = {swdir,"prog_",prog,".hex"}; f2 = {swdir,"data_",prog,".hex"}; f3 = {swdir,"exp_",prog,".txt"};
      $readmemh(f1, dut.u_imem.mem);
      $readmemh(f2, dut.u_dram.mem);
      $readmemh(f3, exp_regs);
      dut.u_dram.mem[CORE>>2] = shamt;            // L2 shift parameter read by the program
      repeat (2) @(posedge clk);
      rst_n = 1;
      t = 0;
      while (!halted && t < 600000) begin @(posedge clk); t = t + 1; end
      repeat (3) @(posedge clk);
      bad = 0;
      if (!halted) bad = 99;
      for (k=1;k<32;k=k+1) if (dut.u_core.rf[k] !== exp_regs[k]) begin
        bad = bad + 1;
        $display("   MISMATCH x%0d : got %08h expected %08h", k, dut.u_core.rf[k], exp_regs[k]);
      end
      l2b  = L2_B / (1 << l2sh);
      edyn = K_DYN * ( l1c_a*$sqrt(L1C_B/1024.0) + l1n_a*$sqrt(L1N_B/1024.0)
                     + l2_a *$sqrt(l2b/1024.0)   + l3_a *$sqrt(L3_B/1024.0) )
           + E_DRAM * (dr_rd + dr_wr);
      eleak = K_LEAK * p_cyc * (L1C_B + L1N_B + l2b + L3_B) / 1024.0;
      r_cyc[idx]=p_cyc; r_ok[idx]=(bad==0); r_ret[idx]=p_ret; r_lu[idx]=p_lu; r_fl[idx]=p_fl; r_ms[idx]=p_ms;
      r_edyn[idx]=edyn; r_eleak[idx]=eleak; r_e[idx]=edyn+eleak; r_chip[idx]=edyn+eleak-E_DRAM*(dr_rd+dr_wr); r_l2m[idx]=l2_m; r_dram[idx]=dr_rd+dr_wr;
      r_hit[idx] = (l1c_h + l1c_m) ? 100.0*l1c_h/(l1c_h+l1c_m) : 0.0;
      if (bad) total_fail = total_fail + 1;
      $display("%-3s lane=%0d L2=%4.0fB | %s | cyc=%7d instr=%6d CPI=%5.2f | L1C hit=%5.1f%% L1N h/m=%0d/%0d L2 h/m=%0d/%0d L3 h/m=%0d/%0d DRAM=%0d",
        prog, lane, l2b, bad ? "FAIL" : "PASS", p_cyc, p_ret, (p_ret? 1.0*p_cyc/p_ret : 0.0),
        r_hit[idx], l1n_h, l1n_m, l2_h, l2_m, l3_h, l3_m, dr_rd+dr_wr);
      if (bad) $display("   >>> %0d check(s) failed in run %s", bad, prog);
    end
  endtask

  integer s, sel_n, sel_g; real best_n, best_g, cmin;
  integer c2,c3,c4;
  initial begin
    if (!$value$plusargs("SWDIR=%s", swdir)) swdir = "sw/out/";
    $display("\n================ PART A : 8-stage pipeline correctness (directed hazard test T0) ================");
    run("T0", 1, 0, 0);
    if ($test$plusargs("QUICK")) begin $display("QUICK mode: T0 only (use this one for waveforms)"); $finish; end
    run("T0", 0, 0, 1);
    run("R1", 1, 0, 11);
    run("R2", 1, 0, 12);
    run("R3", 0, 0, 13);
    $display("  Part A summary: directed T0 (lane on/off) + 3 random hazard programs (~400 instr each) vs golden ISS : %s", (total_fail==0)?"ALL PASS":"FAILURES");
    $display("  pipeline events (T0, lane on): retired=%0d load-use bubbles=%0d taken-branch flushes=%0d memory-wait cycles=%0d",
             r_ret[0], r_lu[0], r_fl[0], r_ms[0]);

    $display("\n================ PART B : memory lane + task-adjustable L2 ================");
    $display("-- Task N : neural matrix-vector (weights in neural window, activations in core region)");
    run("N", 0, 0, 2);          // baseline : shared lane, full L2
    run("N", 1, 0, 3);          // lane, L2 4 KB
    run("N", 1, 1, 4);          // lane, L2 2 KB
    run("N", 1, 2, 5);          // lane, L2 1 KB
    run("N", 1, 3, 6);          // lane, L2 512 B
    $display("-- Task G : general-purpose sweep (2 KB read-modify-write working set, 8 passes)");
    run("G", 1, 0, 7);
    run("G", 1, 1, 8);
    run("G", 1, 2, 9);
    run("G", 1, 3, 10);

    $display("-- Resize cost: 2 KB of dirty data in L2, then shrink L2 to 512 B (F1) versus no resize (F0)");
    run("F0", 1, 0, 14);
    run("F1", 1, 0, 15);
    $display("   resize overhead = %0d cycles (write back dirty L2 lines + invalidate)", r_cyc[15]-r_cyc[14]);

    // ---------------- policy: smallest energy that keeps timing within margin ----------------
    cmin = r_cyc[3]; for (s=4;s<=6;s=s+1) if (r_cyc[s] < cmin) cmin = r_cyc[s];
    sel_n = 3; best_n = r_e[3];
    for (s=3;s<=6;s=s+1) if (r_cyc[s] <= TIMING_MARGIN*cmin && r_e[s] < best_n) begin best_n = r_e[s]; sel_n = s; end
    cmin = r_cyc[7]; for (s=8;s<=10;s=s+1) if (r_cyc[s] < cmin) cmin = r_cyc[s];
    sel_g = 7; best_g = r_e[7];
    for (s=7;s<=10;s=s+1) if (r_cyc[s] <= TIMING_MARGIN*cmin && r_e[s] < best_g) begin best_g = r_e[s]; sel_g = s; end

    $display("\n================ RESULTS TABLE (energy in relative units, ASSUMED coefficients) ================");
    $display("run                         cycles   E_total  E_onchip  onchip/base  L2miss  DRAM-xfers  corehit%%");
    for (s=2;s<=10;s=s+1)
      $display("%-3s %-22s %8.0f %8.0f %8.0f    %6.3f    %6d  %8d   %6.1f",
        (s<=6)?"N":"G",
        (s==2)?"BASE shared lane, L2 4KB":(s==3||s==7)?"lane, L2 4KB":(s==4||s==8)?"lane, L2 2KB":(s==5||s==9)?"lane, L2 1KB":"lane, L2 512B",
        r_cyc[s], r_e[s], r_chip[s], (s<=6)? r_chip[s]/r_chip[2] : r_chip[s]/r_chip[7], r_l2m[s], r_dram[s], r_hit[s]);
    $display("\nPipeline cycle breakdown (task N, lane, L2 4KB): total=%0d = retired %0d + memory-wait %0d + load-use %0d + branch-flush %0d x4 + fill/other %0d",
      r_cyc[3], r_ret[3], r_ms[3], r_lu[3], r_fl[3], r_cyc[3]-r_ret[3]-r_ms[3]-r_lu[3]-4*r_fl[3]);
    $display("Policy result : Task N -> L2 %0d B   |   Task G -> L2 %0d B   (smallest energy within %0.0f%% of best cycles)",
             4096 >> (sel_n-3), 4096 >> (sel_g-7), (TIMING_MARGIN-1.0)*100.0);

    $display("\n================ PART C : constraint check ================");
    c2 = (r_chip[sel_n] <= POWER_TARGET_N * r_chip[2]);
    c3 = (r_cyc[sel_n] <= TIMING_MARGIN * r_cyc[3]) && (r_cyc[sel_g] <= TIMING_MARGIN * r_cyc[7]);
    c4 = (r_hit[3] >= HITRATE_TARGET);
    $display("C1 functional  : all runs match the golden ISS ................ %s", (total_fail==0) ? "PASS":"FAIL");
    $display("C2 power       : N on-chip energy %5.1f%% of baseline (target <= %0.0f%%) ... %s   [incl. DRAM: %5.1f%%]",
             100.0*r_chip[sel_n]/r_chip[2], 100.0*POWER_TARGET_N, c2 ? "PASS":"FAIL", 100.0*r_e[sel_n]/r_e[2]);
    $display("   G on-chip energy %5.1f%% of full-L2 run (informational: must not exceed 100%%)", 100.0*r_chip[sel_g]/r_chip[7]);
    $display("C3 timing(cyc) : adaptive cycles within %0.0f%% of full-L2 cycles (N: %0d vs %0d, G: %0d vs %0d) ... %s",
             (TIMING_MARGIN-1.0)*100.0, r_cyc[sel_n], r_cyc[3], r_cyc[sel_g], r_cyc[7], c3 ? "PASS":"FAIL");
    $display("C4 isolation   : core L1 hit rate with lane = %5.1f%% vs shared lane = %5.1f%% (target >= %0.0f%%) ... %s",
             r_hit[3], r_hit[2], HITRATE_TARGET, c4 ? "PASS":"FAIL");
    $display("   resize overhead with a dirty 2 KB L2: %0d cycles (included only where a program resizes mid-run)", r_cyc[15]-r_cyc[14]);
    $display("C5 clock       : Fmax >= target and WNS >= 0  -> NOT measurable in simulation (needs synthesis + SDC)");

    fd = $fopen("results.csv","w");
    $fdisplay(fd,"task,lane,l2_bytes,cycles,instr,e_dyn,e_leak,e_total,e_onchip,l2_misses,dram_xfers,core_l1_hit,ld_use,flush,memwait");
    for (s=2;s<=10;s=s+1)
      $fdisplay(fd,"%s,%0d,%0d,%0d,%0d,%0.1f,%0.1f,%0.1f,%0.1f,%0d,%0d,%0.2f,%0d,%0d,%0d",(s<=6)?"N":"G",(s==2)?0:1,
        (s==2)?4096:((s<=6)? (4096>>(s-3)) : (4096>>(s-7))), r_cyc[s], r_ret[s], r_edyn[s], r_eleak[s], r_e[s], r_chip[s], r_l2m[s], r_dram[s], r_hit[s], r_lu[s], r_fl[s], r_ms[s]);
    $fclose(fd);
    $display("\nDONE (results.csv written)\n");
    $finish;
  end
endmodule
