// =============================================================================
// mem_cache.sv  -  generic blocking cache engine  (Review-2 base + 2 additions)
// Used for every level: L1-C (core lane), L1-N (neural lane), L2, L3
//
// Protocol (same on upstream slave side and downstream master side):
//   * requester raises valid + fields and HOLDS them until rvalid pulses
//   * rvalid is a one-cycle pulse; one outstanding request per port
//   * word-granular (32-bit) with byte strobes; byte address, word aligned
//
// Policies:  WRITE_BACK=0 : write-through, no-write-allocate   (L1 lanes)
//            WRITE_BACK=1 : write-back,    write-allocate      (L2, L3)
//
// ADDED vs Review-2:
//   (1) Adjustable active size.  cfg_req + cfg_shift_i resizes the cache to
//       SETS >> shift active sets.  Dirty lines are written back first, then all
//       lines are invalidated (S_FLUSH).  cfg_done pulses when finished.
//       Disabled sets are treated as power-gated (see energy model in the TB).
//       Tags now hold the full line address so a resize can never alias.
//   (2) stat_acc : number of array accesses (lookups + fill/evict/flush words),
//       the activity count the energy model needs.
// =============================================================================
module mem_cache #(
  parameter int SETS       = 32,    // power of two, >= 2
  parameter int WAYS       = 2,     // 1 or 2
  parameter int WPL        = 4,     // words per line, power of two, >= 2
  parameter bit WRITE_BACK = 1'b0
)(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        flush_i,      // invalidate all lines; ONLY legal if WRITE_BACK==0
                                    // and only while the cache is idle

  // ---- size configuration (task-dependent) ----
  input  logic        cfg_req,      // one-cycle pulse: start resize
  input  logic [1:0]  cfg_shift_i,  // new active sets = SETS >> cfg_shift_i
  output logic        cfg_done,     // one-cycle pulse when resize finished
  output logic [1:0]  cfg_shift_o,  // current shift

  // ---- upstream (slave) ----
  input  logic        s_valid,
  input  logic        s_we,
  input  logic [31:0] s_addr,
  input  logic [31:0] s_wdata,
  input  logic [3:0]  s_wstrb,
  output logic        s_rvalid,
  output logic [31:0] s_rdata,

  // ---- downstream (master) ----
  output logic        m_valid,
  output logic        m_we,
  output logic [31:0] m_addr,
  output logic [31:0] m_wdata,
  output logic [3:0]  m_wstrb,
  input  logic        m_rvalid,
  input  logic [31:0] m_rdata,

  // ---- research counters ----
  output logic [31:0] stat_hits,
  output logic [31:0] stat_misses,
  output logic [31:0] stat_acc
);

  localparam int OFF_W = $clog2(WPL);
  localparam int IDX_W = $clog2(SETS);
  localparam int TAG_W = 30 - OFF_W;          // full line address

  typedef enum logic [2:0] {S_IDLE, S_EVICT, S_FILL, S_WT, S_RESP, S_FLUSH} state_t;
  state_t state;

  // ---- storage ----
  logic [31:0]      data  [0:SETS*WAYS*WPL-1];
  logic [TAG_W-1:0] tags  [0:SETS*WAYS-1];
  logic [SETS*WAYS-1:0] valid_v;
  logic [SETS*WAYS-1:0] dirty_v;
  logic [SETS-1:0]      lru;

  // ---- configuration state ----
  logic [1:0]       cfg_shift;
  logic             cfg_pend;
  logic [1:0]       cfg_shift_n;
  int               fl_line;
  assign cfg_shift_o = cfg_shift;

  // ---- request decode ----
  logic [OFF_W-1:0] woff;
  logic [IDX_W-1:0] idx_full, idx;
  logic [TAG_W-1:0] tag;
  assign woff     = s_addr[2 +: OFF_W];
  assign idx_full = s_addr[2+OFF_W +: IDX_W];
  assign idx      = idx_full & IDX_W'((SETS >> cfg_shift) - 1);   // only active sets used
  assign tag      = s_addr[2+OFF_W +: TAG_W];

  // ---- lookup ----
  logic hit;
  int   hit_way;
  int   victim_way;
  int   set_base;
  assign set_base = int'(idx) * WAYS;

  always_comb begin
    hit = 1'b0;
    hit_way = 0;
    for (int w = 0; w < WAYS; w++)
      if (valid_v[set_base + w] && (tags[set_base + w] == tag)) begin
        hit = 1'b1;
        hit_way = w;
      end
  end

  always_comb begin
    victim_way = 0;
    if (WAYS > 1) begin
      victim_way = lru[idx] ? 1 : 0;
      for (int w = WAYS - 1; w >= 0; w--)
        if (!valid_v[set_base + w]) victim_way = w;
    end
  end

  // ---- sequencing registers ----
  logic [OFF_W-1:0] wcnt;
  int               vway;
  logic             replay;
  logic [31:0]      rdata_r;

  function automatic logic [31:0] merge(input logic [31:0] old_w,
                                        input logic [31:0] new_w,
                                        input logic [3:0]  strb);
    logic [31:0] r;
    r = old_w;
    for (int b = 0; b < 4; b++)
      if (strb[b]) r[8*b +: 8] = new_w[8*b +: 8];
    return r;
  endfunction

  int hit_didx;
  int vic_didx;
  int fl_didx;
  assign hit_didx = (set_base + hit_way) * WPL + int'(woff);
  assign vic_didx = (set_base + vway)    * WPL + int'(wcnt);
  assign fl_didx  = fl_line * WPL + int'(wcnt);

  wire fl_dirty = valid_v[fl_line] && dirty_v[fl_line];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= S_IDLE;
      wcnt        <= '0;
      vway        <= 0;
      replay      <= 1'b0;
      valid_v     <= '0;
      dirty_v     <= '0;
      lru         <= '0;
      rdata_r     <= '0;
      stat_hits   <= '0;
      stat_misses <= '0;
      stat_acc    <= '0;
      cfg_shift   <= 2'd0;
      cfg_pend    <= 1'b0;
      cfg_shift_n <= 2'd0;
      cfg_done    <= 1'b0;
      fl_line     <= 0;
    end else begin
      cfg_done <= 1'b0;
      if (flush_i) valid_v <= '0;
      if (cfg_req) begin cfg_pend <= 1'b1; cfg_shift_n <= cfg_shift_i; end

      case (state)
        // ------------------------------------------------------------------
        S_IDLE: begin
          if (cfg_pend) begin
            cfg_pend <= 1'b0;
            fl_line  <= 0;
            wcnt     <= '0;
            replay   <= 1'b0;
            state    <= S_FLUSH;
          end else if (s_valid) begin
            stat_acc <= stat_acc + 1;
            if (hit) begin
              if (!replay) stat_hits <= stat_hits + 1;
              replay <= 1'b0;
              lru[idx] <= (hit_way == 0);
              if (!s_we) begin
                rdata_r <= data[hit_didx];
                state   <= S_RESP;
              end else begin
                data[hit_didx] <= merge(data[hit_didx], s_wdata, s_wstrb);
                if (WRITE_BACK) begin
                  dirty_v[set_base + hit_way] <= 1'b1;
                  state <= S_RESP;
                end else begin
                  state <= S_WT;
                end
              end
            end else begin
              if (!replay) stat_misses <= stat_misses + 1;
              if (s_we && !WRITE_BACK) begin
                state <= S_WT;
              end else begin
                vway  <= victim_way;
                wcnt  <= '0;
                state <= (valid_v[set_base + victim_way] &&
                          dirty_v[set_base + victim_way]) ? S_EVICT : S_FILL;
              end
            end
          end
        end
        // ------------------------------------------------------------------
        S_EVICT: if (m_rvalid) begin
          stat_acc <= stat_acc + 1;
          if (wcnt == OFF_W'(WPL - 1)) begin
            wcnt  <= '0;
            state <= S_FILL;
          end else begin
            wcnt <= wcnt + 1'b1;
          end
        end
        // ------------------------------------------------------------------
        S_FILL: if (m_rvalid) begin
          stat_acc <= stat_acc + 1;
          data[vic_didx] <= m_rdata;
          if (wcnt == OFF_W'(WPL - 1)) begin
            tags[set_base + vway]    <= tag;
            valid_v[set_base + vway] <= 1'b1;
            dirty_v[set_base + vway] <= 1'b0;
            wcnt   <= '0;
            replay <= 1'b1;
            state  <= S_IDLE;
          end else begin
            wcnt <= wcnt + 1'b1;
          end
        end
        // ------------------------------------------------------------------
        S_WT:   if (m_rvalid) state <= S_RESP;
        S_RESP: state <= S_IDLE;
        // ------------------------------------------------------------------
        // Resize: write back every dirty line, invalidate all, apply new size
        S_FLUSH: begin
          if (fl_dirty) begin
            if (m_rvalid) begin
              stat_acc <= stat_acc + 1;
              if (wcnt == OFF_W'(WPL - 1)) begin
                wcnt <= '0;
                dirty_v[fl_line] <= 1'b0;
                if (fl_line == SETS*WAYS - 1) begin
                  valid_v <= '0; lru <= '0; cfg_shift <= cfg_shift_n;
                  cfg_done <= 1'b1; state <= S_IDLE;
                end else fl_line <= fl_line + 1;
              end else wcnt <= wcnt + 1'b1;
            end
          end else begin
            if (fl_line == SETS*WAYS - 1) begin
              valid_v <= '0; lru <= '0; cfg_shift <= cfg_shift_n;
              cfg_done <= 1'b1; state <= S_IDLE;
            end else fl_line <= fl_line + 1;
          end
        end
        default: state <= S_IDLE;
      endcase
    end
  end

  // ---- downstream request / upstream response ----
  always_comb begin
    m_valid = 1'b0;
    m_we    = 1'b0;
    m_addr  = '0;
    m_wdata = '0;
    m_wstrb = '0;
    case (state)
      S_EVICT: begin
        m_valid = 1'b1;
        m_we    = 1'b1;
        m_addr  = {tags[set_base + vway], wcnt, 2'b00};
        m_wdata = data[vic_didx];
        m_wstrb = 4'hF;
      end
      S_FILL: begin
        m_valid = 1'b1;
        m_addr  = {tag, wcnt, 2'b00};
      end
      S_WT: begin
        m_valid = 1'b1;
        m_we    = 1'b1;
        m_addr  = s_addr;
        m_wdata = s_wdata;
        m_wstrb = s_wstrb;
      end
      S_FLUSH: if (fl_dirty) begin
        m_valid = 1'b1;
        m_we    = 1'b1;
        m_addr  = {tags[fl_line], wcnt, 2'b00};
        m_wdata = data[fl_didx];
        m_wstrb = 4'hF;
      end
      default: ;
    endcase
  end

  assign s_rvalid = (state == S_RESP);
  assign s_rdata  = rdata_r;

endmodule
