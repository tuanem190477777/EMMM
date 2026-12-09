`ifndef X2P_BACKPRESSURE_SEQ_SV
`define X2P_BACKPRESSURE_SEQ_SV

class x2p_backpressure_seq extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_backpressure_seq)

  function new(string name = "x2p_backpressure_seq");
    super.new(name);
  endfunction

  virtual task body();
    svt_configuration vip_cfg;
    svt_axi_port_configuration master_cfg;
    bit saved_bready, saved_rready;

    p_sequencer.get_cfg(vip_cfg);
    if (!$cast(master_cfg, vip_cfg) || master_cfg == null)
      `uvm_fatal("X2P_BACKPRESSURE_CFG", "Cannot get AXI master port configuration")
    saved_bready = master_cfg.default_bready;
    saved_rready = master_cfg.default_rready;
    master_cfg.default_bready = 0;
    master_cfg.default_rready = 0;
    response_ready_delay = 3;
    super.body();
    master_cfg.default_bready = saved_bready;
    master_cfg.default_rready = saved_rready;
  endtask

  protected virtual task run_scenario();
    data_t payload[] = new[1];
    strobe_t strobes[] = new[1];

    payload[0] = 64'h89AB_CDEF_0123_4567;
    strobes[0] = 8'hFF;

    write_words(access_addr, 8, INCR, 8'h21, payload, strobes);
    read_words(access_addr, 8, INCR, 1, 8'h42);
  endtask
endclass

`endif
