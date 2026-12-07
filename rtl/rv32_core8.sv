
// =============================================================================
// rv32_core8.sv - 8-stage in-order RV32I core
// Pipeline: IF1 | IF2 | ID | RR | EX | M1 | M2 | WB
//
// Hazards:
//   Forwarding M1/M2/WB -> EX
//   Load-use = 1 bubble
//   Branch/jump resolved in EX
//   Memory wait freezes pipeline
//
// Halt: EBREAK (0x00100073)
// Data port: memory-lane protocol
// =============================================================================

module rv32_core8 #(
  parameter [31:0] RESET_PC = 32'h0
)(
  input  logic        clk,
  input  logic        rst_n,

  output logic [31:0] imem_addr,
  output logic        imem_en,
  input  logic [31:0] imem_rdata,

  output logic        dmem_valid,
  output logic        dmem_we,
  output logic [31:0] dmem_addr,
  output logic [31:0] dmem_wdata,
  output logic [3:0]  dmem_wstrb,

  input  logic        dmem_rvalid,
  input  logic [31:0] dmem_rdata,

  output logic        halted,

  output logic [31:0] perf_cycles,
  output logic [31:0] perf_retired,
  output logic [31:0] perf_loaduse,
  output logic [31:0] perf_flush,
  output logic [31:0] perf_memstall
);

  localparam [3:0]
    A_ADD=0, A_SUB=1, A_SLL=2, A_SLT=3, A_SLTU=4,
    A_XOR=5, A_SRL=6, A_SRA=7, A_OR=8, A_AND=9;

  // =========================================================
  // GLOBAL CONTROL
  // =========================================================

  logic freeze, adv, lu_stall, redirect, flush_young;
  logic stop;

  assign freeze = dmem_valid && !dmem_rvalid;
  assign adv    = !freeze;

  // =========================================================
  // IF1 / IF2
  // =========================================================

  logic [31:0] pc;
  logic [31:0] if2_pc;
  logic if2_v;

  assign imem_addr = pc;
  assign imem_en   = adv && !lu_stall;

  // =========================================================
  // ID
  // =========================================================

  logic [31:0] id_pc, id_instr;
  logic id_v;

  wire [31:0] i = id_instr;

  wire [6:0] opc = i[6:0];
  wire [2:0] f3  = i[14:12];
  wire f7b = i[30];

  wire [4:0] d_rd  = i[11:7];
  wire [4:0] d_rs1 = i[19:15];
  wire [4:0] d_rs2 = i[24:20];

  wire [31:0] imm_i = {{20{i[31]}}, i[31:20]};
  wire [31:0] imm_s = {{20{i[31]}}, i[31:25], i[11:7]};
  wire [31:0] imm_b = {{19{i[31]}}, i[31], i[7],
                       i[30:25], i[11:8], 1'b0};
  wire [31:0] imm_u = {i[31:12], 12'b0};
  wire [31:0] imm_j = {{11{i[31]}}, i[31], i[19:12],
                       i[20], i[30:21], 1'b0};

  wire is_lui    = (opc == 7'h37);
  wire is_auipc  = (opc == 7'h17);
  wire is_jal    = (opc == 7'h6f);
  wire is_jalr   = (opc == 7'h67);
  wire is_br     = (opc == 7'h63);
  wire is_ld     = (opc == 7'h03);
  wire is_st     = (opc == 7'h23);
  wire is_opi    = (opc == 7'h13);
  wire is_op     = (opc == 7'h33);
  wire is_ebreak = (i == 32'h00100073);

  logic [3:0] d_alu;
  logic [31:0] d_imm;
  logic d_useimm, d_we, d_u1, d_u2;

  always_comb begin
    d_alu = A_ADD;

    if (is_opi || is_op) begin
      case (f3)
        3'b000: d_alu = (is_op && f7b) ? A_SUB : A_ADD;
        3'b001: d_alu = A_SLL;
        3'b010: d_alu = A_SLT;
        3'b011: d_alu = A_SLTU;
        3'b100: d_alu = A_XOR;
        3'b101: d_alu = f7b ? A_SRA : A_SRL;
        3'b110: d_alu = A_OR;
        default: d_alu = A_AND;
      endcase
    end

    d_imm = imm_i;

    if (is_st) d_imm = imm_s;
    if (is_br) d_imm = imm_b;
    if (is_lui || is_auipc) d_imm = imm_u;
    if (is_jal) d_imm = imm_j;

    d_useimm = !(is_op || is_br);
    d_we = is_lui || is_auipc || is_jal ||
           is_jalr || is_ld || is_opi || is_op;

    d_u1 = !(is_lui || is_auipc || is_jal);
    d_u2 = is_op || is_br || is_st;
  end

  // =========================================================
  // RR - REGISTER READ
  // =========================================================

  logic [31:0] rr_pc, rr_imm;
  logic rr_v;

  logic [4:0] rr_rd, rr_rs1, rr_rs2;
  logic [3:0] rr_alu;
  logic [2:0] rr_f3;

  logic rr_useimm, rr_we, rr_u1, rr_u2;
  logic rr_lui, rr_auipc, rr_jal, rr_jalr;
  logic rr_br, rr_ld, rr_st, rr_ebreak;

  // REGISTER FILE
  logic [31:0] rf [0:31];

  logic wb_wen;
  logic [4:0] wb_waddr;
  logic [31:0] wb_wdata;

  wire [31:0] rf_a =
      (rr_rs1 == 0) ? 32'd0 :
      (wb_wen && wb_waddr == rr_rs1) ? wb_wdata :
      rf[rr_rs1];

  wire [31:0] rf_b =
      (rr_rs2 == 0) ? 32'd0 :
      (wb_wen && wb_waddr == rr_rs2) ? wb_wdata :
      rf[rr_rs2];

  // =========================================================
  // EX
  // =========================================================

  logic [31:0] ex_pc, ex_imm, ex_a, ex_b;
  logic ex_v;

  logic [4:0] ex_rd, ex_rs1, ex_rs2;
  logic [3:0] ex_alu;
  logic [2:0] ex_f3;

  logic ex_useimm, ex_we, ex_lui, ex_auipc;
  logic ex_jal, ex_jalr, ex_br, ex_ld, ex_st, ex_ebreak;

  // =========================================================
  // M1 / M2 / WB
  // =========================================================

  logic [31:0] m1_res, m1_sdata;
  logic m1_v, m1_we, m1_ld, m1_st, m1_ebreak;
  logic [4:0] m1_rd;
  logic [2:0] m1_f3;

  logic [31:0] m2_res, m2_raw;
  logic m2_v, m2_we, m2_ld, m2_ebreak;
  logic [4:0] m2_rd;
  logic [2:0] m2_f3;
  logic [1:0] m2_off;

  logic wb_v, wb_we, wb_ebreak;
  logic [4:0] wb_rd;
  logic [31:0] wb_res;

  // =========================================================
  // M2 LOAD ALIGNMENT
  // =========================================================

  logic [31:0] m2_ldval;
  logic [31:0] sh;

  always_comb begin
    sh = m2_raw >> (8*m2_off);

    case (m2_f3)
      3'b000: m2_ldval = {{24{sh[7]}}, sh[7:0]};
      3'b001: m2_ldval = {{16{sh[15]}}, sh[15:0]};
      3'b100: m2_ldval = {24'b0, sh[7:0]};
      3'b101: m2_ldval = {16'b0, sh[15:0]};
      default: m2_ldval = m2_raw;
    endcase
  end

  wire [31:0] m2_out = m2_ld ? m2_ldval : m2_res;

  // =========================================================
  // FORWARDING
  // =========================================================

  function automatic [31:0] fwd(
    input [4:0] rs,
    input [31:0] orig,
    input mv,
    input mwe,
    input [4:0] mrd,
    input [31:0] mres,
    input nv,
    input nwe,
    input [4:0] nrd,
    input [31:0] nres,
    input wv,
    input wwe,
    input [4:0] wrd,
    input [31:0] wres
  );

    if (rs == 0)
      fwd = 32'd0;
    else if (mv && mwe && mrd == rs)
      fwd = mres;
    else if (nv && nwe && nrd == rs)
      fwd = nres;
    else if (wv && wwe && wrd == rs)
      fwd = wres;
    else
      fwd = orig;

  endfunction

  wire [31:0] fa = fwd(
    ex_rs1, ex_a,
    m1_v, m1_we, m1_rd, m1_res,
    m2_v, m2_we, m2_rd, m2_out,
    wb_v, wb_we, wb_rd, wb_res
  );

  wire [31:0] fb = fwd(
    ex_rs2, ex_b,
    m1_v, m1_we, m1_rd, m1_res,
    m2_v, m2_we, m2_rd, m2_out,
    wb_v, wb_we, wb_rd, wb_res
  );

  // =========================================================
  // ALU
  // =========================================================

  wire [31:0] alu_a =
      ex_auipc ? ex_pc :
      (ex_lui ? 32'd0 : fa);

  wire [31:0] alu_b = ex_useimm ? ex_imm : fb;

  logic [31:0] alu_o;

  always_comb begin
    case (ex_alu)
      A_SUB:  alu_o = alu_a - alu_b;
      A_SLL:  alu_o = alu_a << alu_b[4:0];
      A_SLT:  alu_o = {31'b0, $signed(alu_a) < $signed(alu_b)};
      A_SLTU: alu_o = {31'b0, alu_a < alu_b};
      A_XOR:  alu_o = alu_a ^ alu_b;
      A_SRL:  alu_o = alu_a >> alu_b[4:0];
      A_SRA:  alu_o = $unsigned($signed(alu_a) >>> alu_b[4:0]);
      A_OR:   alu_o = alu_a | alu_b;
      A_AND:  alu_o = alu_a & alu_b;
      default: alu_o = alu_a + alu_b;
    endcase
  end

  // =========================================================
  // BRANCH CONTROL
  // =========================================================

  logic br_t;

  always_comb begin
    case (ex_f3)
      3'b000: br_t = (fa == fb);
      3'b001: br_t = (fa != fb);
      3'b100: br_t = ($signed(fa) < $signed(fb));
      3'b101: br_t = ($signed(fa) >= $signed(fb));
      3'b110: br_t = (fa < fb);
      3'b111: br_t = (fa >= fb);
      default: br_t = 1'b0;
    endcase
  end

  wire ex_taken =
      ex_v && ((ex_br && br_t) || ex_jal || ex_jalr);

  wire [31:0] ex_target =
      ex_jalr ? ((fa + ex_imm) & 32'hffff_fffe) :
                (ex_pc + ex_imm);

  wire [31:0] ex_res =
      (ex_jal || ex_jalr) ? (ex_pc + 32'd4) : alu_o;

  assign redirect = adv && ex_taken;

  assign flush_young =
      adv && (ex_taken || (ex_v && ex_ebreak));

  // =========================================================
  // LOAD-USE HAZARD
  // =========================================================

  assign lu_stall =
      rr_v && ex_v && ex_ld && ex_we && (ex_rd != 0) &&
      ((rr_u1 && rr_rs1 == ex_rd) ||
       (rr_u2 && rr_rs2 == ex_rd));

  // =========================================================
  // MEMORY DATA PORT
  // =========================================================

  logic [31:0] st_data;
  logic [3:0] st_strb;

  always_comb begin
    case (m1_f3[1:0])
      2'b00: begin
        st_data = {4{m1_sdata[7:0]}};
        st_strb = 4'b0001 << m1_res[1:0];
      end

      2'b01: begin
        st_data = {2{m1_sdata[15:0]}};
        st_strb = m1_res[1] ? 4'b1100 : 4'b0011;
      end

      default: begin
        st_data = m1_sdata;
        st_strb = 4'b1111;
      end
    endcase
  end

  assign dmem_valid = m1_v && (m1_ld || m1_st);
  assign dmem_we    = m1_st;
  assign dmem_addr  = {m1_res[31:2], 2'b00};
  assign dmem_wdata = st_data;
  assign dmem_wstrb = m1_st ? st_strb : 4'b0;

  // =========================================================
  // REGISTER FILE WRITEBACK CONTROL
  // =========================================================

  assign wb_wen   = wb_v && wb_we && (wb_rd != 0);
  assign wb_waddr = wb_rd;
  assign wb_wdata = wb_res;

  integer k;

  // =========================================================
  // MAIN PIPELINE AND REGISTER FILE SEQUENTIAL LOGIC
  // =========================================================

  always_ff @(posedge clk or negedge rst_n) begin

    if (!rst_n) begin

      // Reset register file in the SAME process as writeback
      for (k = 0; k < 32; k = k + 1)
        rf[k] <= 32'd0;

      pc <= RESET_PC;

      if2_v <= 0;
      id_v  <= 0;
      rr_v  <= 0;
      ex_v  <= 0;
      m1_v  <= 0;
      m2_v  <= 0;
      wb_v  <= 0;

      stop   <= 0;
      halted <= 0;

      perf_cycles   <= 0;
      perf_retired  <= 0;
      perf_loaduse  <= 0;
      perf_flush    <= 0;
      perf_memstall <= 0;

      if2_pc  <= 0;
      id_pc   <= 0;
      id_instr <= 0;

    end else begin

      // Register file WB write
      if (wb_wen)
        rf[wb_waddr] <= wb_wdata;

      if (!halted)
        perf_cycles <= perf_cycles + 1;

      if (freeze && !halted)
        perf_memstall <= perf_memstall + 1;

      if (adv) begin

        // WB retire
        if (wb_v) begin
          perf_retired <= perf_retired + 1;
          if (wb_ebreak)
            halted <= 1;
        end

        // M2 -> WB
        wb_v      <= m2_v;
        wb_we     <= m2_we;
        wb_rd     <= m2_rd;
        wb_res    <= m2_out;
        wb_ebreak <= m2_ebreak;

        // M1 -> M2
        m2_v      <= m1_v;
        m2_we     <= m1_we;
        m2_rd     <= m1_rd;
        m2_res    <= m1_res;
        m2_ld     <= m1_ld;
        m2_f3     <= m1_f3;
        m2_off    <= m1_res[1:0];
        m2_raw    <= dmem_rdata;
        m2_ebreak <= m1_ebreak;

        // EX -> M1
        m1_v      <= ex_v;
        m1_we     <= ex_we;
        m1_rd     <= ex_rd;
        m1_res    <= ex_res;
        m1_ld     <= ex_ld && ex_v;
        m1_st     <= ex_st && ex_v;
        m1_f3     <= ex_f3;
        m1_sdata  <= fb;
        m1_ebreak <= ex_ebreak && ex_v;

        if (lu_stall) begin

          ex_v <= 0;
          perf_loaduse <= perf_loaduse + 1;

        end else begin

          // RR -> EX
          ex_v      <= rr_v && !flush_young;
          ex_pc     <= rr_pc;
          ex_imm    <= rr_imm;
          ex_a      <= rf_a;
          ex_b      <= rf_b;
          ex_rd     <= rr_rd;
          ex_rs1    <= rr_rs1;
          ex_rs2    <= rr_rs2;
          ex_alu    <= rr_alu;
          ex_f3     <= rr_f3;
          ex_useimm <= rr_useimm;
          ex_we     <= rr_we;
          ex_lui    <= rr_lui;
          ex_auipc  <= rr_auipc;
          ex_jal    <= rr_jal;
          ex_jalr   <= rr_jalr;
          ex_br     <= rr_br;
          ex_ld     <= rr_ld;
          ex_st     <= rr_st;
          ex_ebreak <= rr_ebreak;

          // ID -> RR
          rr_v      <= id_v && !flush_young;
          rr_pc     <= id_pc;
          rr_imm    <= d_imm;
          rr_rd     <= d_rd;
          rr_rs1    <= d_rs1;
          rr_rs2    <= d_rs2;
          rr_alu    <= d_alu;
          rr_f3     <= f3;
          rr_useimm <= d_useimm;
          rr_we     <= d_we;
          rr_u1     <= d_u1;
          rr_u2     <= d_u2;
          rr_lui    <= is_lui;
          rr_auipc  <= is_auipc;
          rr_jal    <= is_jal;
          rr_jalr   <= is_jalr;
          rr_br     <= is_br;
          rr_ld     <= is_ld;
          rr_st     <= is_st;
          rr_ebreak <= is_ebreak;

          // IF2 -> ID
          id_v     <= if2_v && !flush_young;
          id_pc    <= if2_pc;
          id_instr <= imem_rdata;

          // IF1 -> IF2
          if2_v  <= !stop && !redirect && !flush_young;
          if2_pc <= pc;

          if (redirect) begin
            pc <= ex_target;
            perf_flush <= perf_flush + 1;
          end else if (!stop) begin
            pc <= pc + 4;
          end

          if (ex_v && ex_ebreak)
            stop <= 1;

        end
      end
    end
  end

endmodule

