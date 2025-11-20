`timescale 1ns/1ps

module lint_dcache_tb;
  import lint_dcache_pkg::*;

  localparam int ADDR_WIDTH  = 32;
  localparam int DATA_WIDTH  = 32;
  localparam int CACHE_BYTES = 8192;
  localparam int LINE_BYTES  = 32;
  localparam int NUM_WAY     = 4;
  localparam int BEAT_BYTES  = DATA_WIDTH / 8;
  localparam int BEAT_LSB    = (BEAT_BYTES > 1) ? $clog2(BEAT_BYTES) : 0;
  localparam int NUM_SET     = CACHE_BYTES / (LINE_BYTES * NUM_WAY);
  localparam int SET_STRIDE  = LINE_BYTES * NUM_SET;
  localparam int MEM_WORDS   = 1 << 12;

  logic clk;
  logic rst_n;

  logic                     cpu_req;
  logic [ADDR_WIDTH-1:0]    cpu_addr;
  logic [DATA_WIDTH-1:0]    cpu_wdata;
  logic [DATA_WIDTH/8-1:0]  cpu_be;
  logic                     cpu_we;
  logic                     cpu_gnt;
  logic [DATA_WIDTH-1:0]    cpu_rdata;
  logic                     cpu_rvalid;

  logic                     mem_req;
  logic [ADDR_WIDTH-1:0]    mem_addr;
  logic [DATA_WIDTH-1:0]    mem_wdata;
  logic [DATA_WIDTH/8-1:0]  mem_be;
  logic                     mem_we;
  logic                     mem_gnt;
  logic [DATA_WIDTH-1:0]    mem_rdata;
  logic                     mem_rvalid;

  lint_dcache #(
      .ADDR_WIDTH (ADDR_WIDTH),
      .DATA_WIDTH (DATA_WIDTH),
      .CACHE_BYTES(CACHE_BYTES),
      .LINE_BYTES (LINE_BYTES),
      .NUM_WAY    (NUM_WAY)
  ) dut (
      .clk       (clk),
      .rst_n     (rst_n),
      .cpu_req   (cpu_req),
      .cpu_addr  (cpu_addr),
      .cpu_wdata (cpu_wdata),
      .cpu_be    (cpu_be),
      .cpu_we    (cpu_we),
      .cpu_gnt   (cpu_gnt),
      .cpu_rdata (cpu_rdata),
      .cpu_rvalid(cpu_rvalid),
      .mem_req   (mem_req),
      .mem_addr  (mem_addr),
      .mem_wdata (mem_wdata),
      .mem_be    (mem_be),
      .mem_we    (mem_we),
      .mem_gnt   (mem_gnt),
      .mem_rdata (mem_rdata),
      .mem_rvalid(mem_rvalid)
  );

  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  logic [DATA_WIDTH-1:0] backing_mem [0:MEM_WORDS-1];

  initial begin
    for (int i = 0; i < MEM_WORDS; i++) begin
      backing_mem[i] = 32'h1000_0000 + i;
    end
  end

  typedef struct {
    logic [ADDR_WIDTH-1:0] addr;
    int unsigned           delay;
  } read_req_t;

  read_req_t rd_q[$];

  assign mem_gnt = mem_req;

  function automatic int unsigned addr_to_word(input logic [ADDR_WIDTH-1:0] addr);
    return addr >> BEAT_LSB;
  endfunction

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mem_rvalid <= 1'b0;
      mem_rdata  <= '0;
      rd_q.delete();
    end else begin
      mem_rvalid <= 1'b0;
      if (mem_req && mem_gnt) begin
        if (mem_we) begin
          int unsigned word_idx = addr_to_word(mem_addr);
          for (int b = 0; b < BEAT_BYTES; b++) begin
            if (mem_be[b]) begin
              backing_mem[word_idx][b*8 +: 8] <= mem_wdata[b*8 +: 8];
            end
          end
        end else begin
          read_req_t new_req;
          new_req.addr  = mem_addr;
          new_req.delay = 2;
          rd_q.push_back(new_req);
        end
      end
      if (!rd_q.empty()) begin
        if (rd_q[0].delay == 0) begin
          mem_rvalid <= 1'b1;
          mem_rdata  <= backing_mem[addr_to_word(rd_q[0].addr)];
          rd_q.pop_front();
        end else begin
          rd_q[0].delay -= 1;
        end
      end
    end
  end

  task automatic cpu_clear();
    cpu_req   = 1'b0;
    cpu_addr  = '0;
    cpu_wdata = '0;
    cpu_be    = {DATA_WIDTH/8{1'b0}};
    cpu_we    = 1'b0;
  endtask

  task automatic cpu_write(
      input logic [ADDR_WIDTH-1:0] addr,
      input logic [DATA_WIDTH-1:0] data,
      input logic [DATA_WIDTH/8-1:0] be);
    cpu_req   <= 1'b1;
    cpu_addr  <= addr;
    cpu_wdata <= data;
    cpu_be    <= be;
    cpu_we    <= 1'b1;
    @(posedge clk);
    while (!cpu_gnt) begin
      @(posedge clk);
    end
    cpu_req <= 1'b0;
    @(posedge clk);
    cpu_we  <= 1'b0;
  endtask

  task automatic cpu_read(
      input  logic [ADDR_WIDTH-1:0] addr,
      output logic [DATA_WIDTH-1:0] data);
    cpu_req  <= 1'b1;
    cpu_addr <= addr;
    cpu_be   <= {DATA_WIDTH/8{1'b1}};
    cpu_we   <= 1'b0;
    @(posedge clk);
    while (!cpu_gnt) begin
      @(posedge clk);
    end
    cpu_req <= 1'b0;
    @(posedge clk);
    while (!cpu_rvalid) begin
      @(posedge clk);
    end
    data = cpu_rdata;
  endtask

  initial begin
    cpu_clear();
    rst_n = 1'b0;
    repeat (5) @(posedge clk);
    rst_n = 1'b1;
    repeat (5) @(posedge clk);

    logic [DATA_WIDTH-1:0] rdata;
    logic [DATA_WIDTH-1:0] expected;

    // Cold read miss then fill
    logic [ADDR_WIDTH-1:0] rd_addr0 = 32'h0000_0040;
    cpu_read(rd_addr0, rdata);
    expected = backing_mem[addr_to_word(rd_addr0)];
    if (rdata !== expected) begin
      $fatal(1, "Read mismatch after refill exp=%h got=%h", expected, rdata);
    end

    // Write hit and read back
    logic [ADDR_WIDTH-1:0] wr_addr = 32'h0000_0044;
    cpu_write(wr_addr, 32'hDEAD_BEEF, 4'hF);
    cpu_read(wr_addr, rdata);
    if (rdata !== 32'hDEAD_BEEF) begin
      $fatal(1, "Write/read hit mismatch got=%h", rdata);
    end

    // Fill all ways within one set with dirty lines
    for (int i = 0; i < NUM_WAY; i++) begin
      logic [ADDR_WIDTH-1:0] addr = 32'h0000_0200 + i * SET_STRIDE;
      cpu_write(addr, 32'hA000_0000 + i, 4'hF);
    end

    // Access fifth address to evict way 0 and trigger writeback
    logic [ADDR_WIDTH-1:0] evict_addr = 32'h0000_0200 + NUM_WAY * SET_STRIDE;
    cpu_read(evict_addr, rdata);

    // Ensure data written back stayed in memory
    logic [ADDR_WIDTH-1:0] first_addr = 32'h0000_0200;
    cpu_read(first_addr, rdata);
    if (rdata !== 32'hA000_0000) begin
      $fatal(1, "Evicted line data mismatch got=%h", rdata);
    end

    $display("All cache tests passed");
    $finish;
  end

endmodule
