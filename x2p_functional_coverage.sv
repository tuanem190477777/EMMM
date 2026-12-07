`ifndef X2P_FUNCTIONAL_COVERAGE_SV
`define X2P_FUNCTIONAL_COVERAGE_SV

class x2p_functional_coverage;
  covergroup request_cg with function sample(bit wr, int kind, int bytes, int beats, int depth, bit reused);
    option.per_instance = 1;
    direction: coverpoint wr;
    burst: coverpoint kind { bins fixed = {0}; bins incr = {1}; bins wrap = {2}; }
    size_bytes: coverpoint bytes { bins sizes[] = {1,2,4,8}; }
    length: coverpoint beats { bins lengths[] = {[1:16]}; }
    wrap_length: coverpoint beats iff (kind == 2) { bins lengths[] = {2,4,8,16}; }
    outstanding: coverpoint depth { bins single = {1}; bins multiple = {[2:$]}; }
    id_reuse: coverpoint reused;
    burst_size_dir: cross burst, size_bytes, direction;
  endgroup

  covergroup apb_cg with function sample(int port, bit wr, int waits);
    option.per_instance = 1;
    slave: coverpoint port { bins slaves[] = {[0:31]}; }
    direction: coverpoint wr;
    wait_cycles: coverpoint waits { bins no_wait = {0}; bins stalled = {[1:$]}; }
    slave_dir_wait: cross slave, direction, wait_cycles;
  endgroup

  covergroup route_cg with function sample(int port, bit wr, int position);
    option.per_instance = 1;
    slave: coverpoint port { bins slaves[] = {[0:31]}; }
    direction: coverpoint wr;
    window_position: coverpoint position {
      bins first_word = {0}; bins midpoint = {1}; bins last_word = {2};
    }
    slave_dir_offset: cross slave, direction, window_position;
  endgroup

  covergroup strobe_cg with function sample(int bytes, int lane, logic [7:0] strb, logic [7:0] mask);
    option.per_instance = 1;
    size_bytes: coverpoint bytes { bins sizes[] = {1,2,4,8}; }
    start_lane: coverpoint lane { bins low = {[0:3]}; bins high = {[4:7]}; }
    pattern: coverpoint (strb == 0 ? 0 : (strb == mask ? 1 : 2)) {
      bins zero = {0}; bins full = {1}; bins partial = {2};
    }
    zero_lo: coverpoint (strb[3:0] == 0) iff (bytes == 8);
    zero_hi: coverpoint (strb[7:4] == 0) iff (bytes == 8);
    split_word_strobes: cross zero_lo, zero_hi;
  endgroup

  covergroup rsp_cg with function sample(bit wr, bit mapped, logic [1:0] code, bit stalled);
    option.per_instance = 1;
    direction: coverpoint wr;
    target_mapped: coverpoint mapped;
    response: coverpoint code { bins okay = {0}; bins slverr = {2}; bins decerr = {3}; }
    backpressure: coverpoint stalled;
    map_response: cross direction, target_mapped, response;
    response_stall: cross direction, backpressure;
  endgroup

  covergroup error_cg with function sample(bit wr, bit propagate, bit waited, bit split, bit upper);
    option.per_instance = 1;
    direction: coverpoint wr;
    propagation_enabled: coverpoint propagate;
    apb_waited: coverpoint waited;
    split_word: coverpoint upper iff (split);
    slave_error_policy: cross direction, propagation_enabled, apb_waited;
    split_error_location: cross direction, split_word;
  endgroup

  covergroup events_cg with function sample(int event_id);
    option.per_instance = 1;
    observed: coverpoint event_id {
      bins split_read_second_word_wait = {3};
      bins idle_reset = {11};
      bins reset_after_traffic = {12};
      bins same_address_same_edge_handshake = {13};
    }
  endgroup

  function new();
    request_cg = new();
    apb_cg = new();
    route_cg = new();
    strobe_cg = new();
    rsp_cg = new();
    error_cg = new();
    events_cg = new();
  endfunction
endclass

`endif
