package lint_dcache_pkg;

  // Returns the replacement way encoded as 2-bit value for a 4-way PLRU tree.
  function automatic logic [1:0] plru_pick4(input logic [2:0] state);
    logic [1:0] way;
    if (state[2] == 1'b0) begin
      way = (state[1] == 1'b0) ? 2'd0 : 2'd1;
    end else begin
      way = (state[0] == 1'b0) ? 2'd2 : 2'd3;
    end
    return way;
  endfunction

  // Updates the PLRU tree based on the accessed way.
  function automatic logic [2:0] plru_update4(
      input logic [2:0] state,
      input logic [1:0] access_way);
    logic [2:0] next_state = state;
    unique case (access_way)
      2'd0: begin
        next_state[2] = 1'b1;
        next_state[1] = 1'b1;
      end
      2'd1: begin
        next_state[2] = 1'b1;
        next_state[1] = 1'b0;
      end
      2'd2: begin
        next_state[2] = 1'b0;
        next_state[0] = 1'b1;
      end
      default: begin
        next_state[2] = 1'b0;
        next_state[0] = 1'b0;
      end
    endcase
    return next_state;
  endfunction

endpackage : lint_dcache_pkg
