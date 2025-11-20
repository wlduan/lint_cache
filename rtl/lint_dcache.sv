`timescale 1ns/1ps

module lint_dcache #(
    parameter int ADDR_WIDTH   = 32,
    parameter int DATA_WIDTH   = 32,
    parameter int CACHE_BYTES  = 8192,
    parameter int LINE_BYTES   = 32,
    parameter int NUM_WAY      = 4
) (
    input  logic                     clk,
    input  logic                     rst_n,
    // CPU side Lint bus (cache acts as slave)
    input  logic                     cpu_req,
    input  logic [ADDR_WIDTH-1:0]    cpu_addr,
    input  logic [DATA_WIDTH-1:0]    cpu_wdata,
    input  logic [DATA_WIDTH/8-1:0]  cpu_be,
    input  logic                     cpu_we,
    output logic                     cpu_gnt,
    output logic [DATA_WIDTH-1:0]    cpu_rdata,
    output logic                     cpu_rvalid,
    // Memory side Lint bus (cache acts as master)
    output logic                     mem_req,
    output logic [ADDR_WIDTH-1:0]    mem_addr,
    output logic [DATA_WIDTH-1:0]    mem_wdata,
    output logic [DATA_WIDTH/8-1:0]  mem_be,
    output logic                     mem_we,
    input  logic                     mem_gnt,
    input  logic [DATA_WIDTH-1:0]    mem_rdata,
    input  logic                     mem_rvalid
);
  import lint_dcache_pkg::*;

  localparam int BEAT_BYTES      = DATA_WIDTH / 8;
  localparam int LINE_BITS       = LINE_BYTES * 8;
  localparam int NUM_SET         = CACHE_BYTES / (LINE_BYTES * NUM_WAY);
  localparam int OFFSET_BITS     = $clog2(LINE_BYTES);
  localparam int INDEX_BITS      = $clog2(NUM_SET);
  localparam int TAG_WIDTH       = ADDR_WIDTH - INDEX_BITS - OFFSET_BITS;
  localparam int LINE_BEATS      = LINE_BYTES / BEAT_BYTES;
  localparam int BEAT_INDEX_BITS = (LINE_BEATS > 1) ? $clog2(LINE_BEATS) : 1;
  localparam int BEAT_LSB        = (BEAT_BYTES > 1) ? $clog2(BEAT_BYTES) : 0;
  localparam int BEAT_CNT_BITS   = (LINE_BEATS > 1) ? $clog2(LINE_BEATS + 1) : 1;
  localparam logic [BEAT_BYTES-1:0] FULL_BE = {BEAT_BYTES{1'b1}};

  initial begin
    if (DATA_WIDTH % 8 != 0) begin
      $fatal(1, "DATA_WIDTH must be a multiple of 8");
    end
    if (CACHE_BYTES % (LINE_BYTES * NUM_WAY) != 0) begin
      $fatal(1, "CACHE_BYTES must be divisible by LINE_BYTES * NUM_WAY");
    end
    if (LINE_BYTES < BEAT_BYTES) begin
      $fatal(1, "LINE_BYTES must be at least DATA_WIDTH/8");
    end
    if ((LINE_BYTES & (LINE_BYTES - 1)) != 0) begin
      $fatal(1, "LINE_BYTES must be a power of two");
    end
    if ((NUM_SET & (NUM_SET - 1)) != 0) begin
      $fatal(1, "NUM_SET must be a power of two");
    end
    if (NUM_SET < 2) begin
      $fatal(1, "NUM_SET must be at least two");
    end
    if (LINE_BYTES % BEAT_BYTES != 0) begin
      $fatal(1, "LINE_BYTES must be a multiple of DATA_WIDTH/8");
    end
    if (TAG_WIDTH <= 0) begin
      $fatal(1, "TAG_WIDTH must be positive");
    end
    if (NUM_WAY != 4) begin
      $fatal(1, "NUM_WAY must be four for this implementation");
    end
    if (ADDR_WIDTH <= (BEAT_LSB + BEAT_CNT_BITS)) begin
      $fatal(1, "ADDR_WIDTH is too small for the configured geometry");
    end
  end

  typedef struct packed {
    logic                 valid;
    logic                 dirty;
    logic [TAG_WIDTH-1:0] tag;
  } tag_entry_t;

  typedef logic [LINE_BITS-1:0] line_t;

  typedef enum logic [1:0] {
    S_IDLE      = 2'd0,
    S_WRITEBACK = 2'd1,
    S_REFILL    = 2'd2
  } state_e;

  tag_entry_t tag_array [NUM_SET-1:0][NUM_WAY-1:0];
  line_t      data_array[NUM_SET-1:0][NUM_WAY-1:0];
  logic [2:0] plru_array[NUM_SET-1:0];

  state_e state;

  line_t refill_buffer;
  line_t evict_buffer;

  logic [TAG_WIDTH-1:0]       active_tag;
  logic [INDEX_BITS-1:0]      active_index;
  logic [BEAT_INDEX_BITS-1:0] active_beat;
  logic [$clog2(NUM_WAY)-1:0] active_way;
  logic [ADDR_WIDTH-1:0]      active_base_addr;

  logic [ADDR_WIDTH-1:0]      evict_base_addr;

  logic                      pending_we;
  logic [BEAT_BYTES-1:0]     pending_be;
  logic [DATA_WIDTH-1:0]     pending_wdata;

  logic [BEAT_CNT_BITS-1:0]  refill_send_cnt;
  logic [BEAT_CNT_BITS-1:0]  refill_recv_cnt;
  logic [BEAT_CNT_BITS-1:0]  wb_send_cnt;

  logic [OFFSET_BITS-1:0]     cpu_offset;
  logic [INDEX_BITS-1:0]      cpu_index;
  logic [TAG_WIDTH-1:0]       cpu_tag;
  logic [BEAT_INDEX_BITS-1:0] cpu_beat;

  assign cpu_offset = cpu_addr[OFFSET_BITS-1:0];
  assign cpu_index  = cpu_addr[OFFSET_BITS +: INDEX_BITS];
  assign cpu_tag    = cpu_addr[ADDR_WIDTH-1 -: TAG_WIDTH];

  generate
    if (LINE_BEATS > 1) begin : gen_cpu_beat
      assign cpu_beat = cpu_offset[OFFSET_BITS-1:BEAT_LSB];
    end else begin : gen_cpu_beat_single
      assign cpu_beat = '0;
    end
  endgenerate

  logic [NUM_WAY-1:0]        hit_vec;
  logic                      hit;
  logic [$clog2(NUM_WAY)-1:0] hit_way;
  logic [$clog2(NUM_WAY)-1:0] victim_way;
  logic [$clog2(NUM_WAY)-1:0] first_invalid_way;
  logic                      has_invalid;
  logic                      need_writeback;

  always_comb begin
    hit_vec          = '0;
    has_invalid      = 1'b0;
    first_invalid_way = '0;
    for (int w = 0; w < NUM_WAY; w++) begin
      if (tag_array[cpu_index][w].valid &&
          tag_array[cpu_index][w].tag == cpu_tag) begin
        hit_vec[w] = 1'b1;
      end
      if (!tag_array[cpu_index][w].valid && !has_invalid) begin
        has_invalid       = 1'b1;
        first_invalid_way = w[$clog2(NUM_WAY)-1:0];
      end
    end
  end

  assign hit = |hit_vec;

  always_comb begin
    hit_way = '0;
    for (int w = 0; w < NUM_WAY; w++) begin
      if (hit_vec[w]) begin
        hit_way = w[$clog2(NUM_WAY)-1:0];
      end
    end
  end

  always_comb begin
    logic [2:0] plru_state = plru_array[cpu_index];
    victim_way = has_invalid ? first_invalid_way : plru_pick4(plru_state);
  end

  assign need_writeback = tag_array[cpu_index][victim_way].valid &&
                          tag_array[cpu_index][victim_way].dirty;

  function automatic line_t apply_write(
      input line_t line_in,
      input logic [DATA_WIDTH-1:0] wdata,
      input logic [BEAT_BYTES-1:0] be,
      input logic [BEAT_INDEX_BITS-1:0] beat);
    line_t line_out = line_in;
    int base = beat * DATA_WIDTH;
    for (int b = 0; b < BEAT_BYTES; b++) begin
      if (be[b]) begin
        line_out[base + b*8 +: 8] = wdata[b*8 +: 8];
      end
    end
    return line_out;
  endfunction

  function automatic logic [DATA_WIDTH-1:0] read_word(
      input line_t line_in,
      input logic [BEAT_INDEX_BITS-1:0] beat);
    logic [DATA_WIDTH-1:0] word;
    int base = beat * DATA_WIDTH;
    word = line_in[base +: DATA_WIDTH];
    return word;
  endfunction

  function automatic logic [ADDR_WIDTH-1:0] compose_addr(
      input logic [TAG_WIDTH-1:0] tag,
      input logic [INDEX_BITS-1:0] index);
    logic [ADDR_WIDTH-1:0] addr;
    addr = {tag, index, {OFFSET_BITS{1'b0}}};
    return addr;
  endfunction

  function automatic logic [ADDR_WIDTH-1:0] beat_address(
      input logic [ADDR_WIDTH-1:0] base,
      input logic [BEAT_CNT_BITS-1:0] beat);
    logic [ADDR_WIDTH-1:0] offset;
    offset = {{(ADDR_WIDTH-BEAT_CNT_BITS){1'b0}}, beat} << BEAT_LSB;
    return base + offset;
  endfunction

  logic request_fire;
  assign cpu_gnt = cpu_req && (state == S_IDLE);
  assign request_fire = cpu_req && cpu_gnt;

  // Sequential logic
  integer si;
  integer wi;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state            <= S_IDLE;
      cpu_rdata        <= '0;
      cpu_rvalid       <= 1'b0;
      mem_req          <= 1'b0;
      mem_we           <= 1'b0;
      mem_addr         <= '0;
      mem_wdata        <= '0;
      mem_be           <= '0;
      refill_send_cnt  <= '0;
      refill_recv_cnt  <= '0;
      wb_send_cnt      <= '0;
      pending_we       <= 1'b0;
      pending_be       <= '0;
      pending_wdata    <= '0;
      active_tag       <= '0;
      active_index     <= '0;
      active_beat      <= '0;
      active_way       <= '0;
      active_base_addr <= '0;
      evict_base_addr  <= '0;
      refill_buffer    <= '0;
      evict_buffer     <= '0;
      for (si = 0; si < NUM_SET; si++) begin
        plru_array[si] <= '0;
        for (wi = 0; wi < NUM_WAY; wi++) begin
          tag_array[si][wi].valid <= 1'b0;
          tag_array[si][wi].dirty <= 1'b0;
          tag_array[si][wi].tag   <= '0;
          data_array[si][wi]      <= '0;
        end
      end
    end else begin
      cpu_rvalid <= 1'b0;

      if (mem_req && mem_gnt) begin
        mem_req <= 1'b0;
        if (state == S_WRITEBACK && wb_send_cnt < LINE_BEATS) begin
          wb_send_cnt <= wb_send_cnt + 1'b1;
        end else if (state == S_REFILL && refill_send_cnt < LINE_BEATS) begin
          refill_send_cnt <= refill_send_cnt + 1'b1;
        end
      end

      case (state)
        S_IDLE: begin
          mem_we <= 1'b0;
          mem_be <= '0;
          if (request_fire) begin
            active_index     <= cpu_index;
            active_tag       <= cpu_tag;
            active_beat      <= cpu_beat;
            active_way       <= hit ? hit_way : victim_way;
            active_base_addr <= compose_addr(cpu_tag, cpu_index);
            pending_we       <= cpu_we;
            pending_be       <= cpu_be;
            pending_wdata    <= cpu_wdata;
            if (hit) begin
              if (cpu_we) begin
                line_t updated = apply_write(
                    data_array[cpu_index][hit_way],
                    cpu_wdata,
                    cpu_be,
                    cpu_beat);
                data_array[cpu_index][hit_way]      <= updated;
                tag_array[cpu_index][hit_way].valid <= 1'b1;
                tag_array[cpu_index][hit_way].dirty <= 1'b1;
              end else begin
                cpu_rdata  <= read_word(data_array[cpu_index][hit_way], cpu_beat);
                cpu_rvalid <= 1'b1;
              end
              plru_array[cpu_index] <= plru_update4(plru_array[cpu_index], hit_way);
            end else begin
              refill_buffer   <= '0;
              refill_send_cnt <= '0;
              refill_recv_cnt <= '0;
              wb_send_cnt     <= '0;
              evict_buffer    <= data_array[cpu_index][victim_way];
              evict_base_addr <= compose_addr(tag_array[cpu_index][victim_way].tag, cpu_index);
              if (need_writeback) begin
                state <= S_WRITEBACK;
              end else begin
                state <= S_REFILL;
              end
            end
          end
        end

        S_WRITEBACK: begin
          if (!mem_req && wb_send_cnt < LINE_BEATS) begin
            mem_req   <= 1'b1;
            mem_we    <= 1'b1;
            mem_be    <= FULL_BE;
            mem_addr  <= beat_address(evict_base_addr, wb_send_cnt);
            mem_wdata <= read_word(evict_buffer, wb_send_cnt[BEAT_INDEX_BITS-1:0]);
          end else if (!mem_req && wb_send_cnt == LINE_BEATS) begin
            mem_we <= 1'b0;
            mem_be <= '0;
          end
          if (wb_send_cnt == LINE_BEATS && !mem_req) begin
            refill_send_cnt <= '0;
            refill_recv_cnt <= '0;
            state           <= S_REFILL;
          end
        end

        S_REFILL: begin
          if (!mem_req && refill_send_cnt < LINE_BEATS) begin
            mem_req   <= 1'b1;
            mem_we    <= 1'b0;
            mem_be    <= FULL_BE;
            mem_addr  <= beat_address(active_base_addr, refill_send_cnt);
            mem_wdata <= '0;
          end else if (!mem_req && refill_send_cnt == LINE_BEATS) begin
            mem_be <= '0;
          end
          if (mem_rvalid && refill_recv_cnt < LINE_BEATS) begin
            logic [BEAT_INDEX_BITS-1:0] recv_idx;
            recv_idx = refill_recv_cnt[BEAT_INDEX_BITS-1:0];
            refill_buffer <= apply_write(refill_buffer, mem_rdata, FULL_BE, recv_idx);
            refill_recv_cnt <= refill_recv_cnt + 1'b1;
          end
          if ((refill_recv_cnt == LINE_BEATS) &&
              (refill_send_cnt == LINE_BEATS) &&
              !mem_req) begin
            line_t new_line = refill_buffer;
            if (pending_we) begin
              new_line = apply_write(new_line, pending_wdata, pending_be, active_beat);
            end
            data_array[active_index][active_way]      <= new_line;
            tag_array[active_index][active_way].valid <= 1'b1;
            tag_array[active_index][active_way].dirty <= pending_we;
            tag_array[active_index][active_way].tag   <= active_tag;
            plru_array[active_index] <= plru_update4(plru_array[active_index], active_way);
            if (!pending_we) begin
              cpu_rdata  <= read_word(new_line, active_beat);
              cpu_rvalid <= 1'b1;
            end
            state <= S_IDLE;
          end
        end

        default: begin
          state <= S_IDLE;
        end
      endcase
    end
  end

endmodule
