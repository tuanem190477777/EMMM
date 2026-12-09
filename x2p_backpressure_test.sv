`ifndef X2P_BACKPRESSURE_TEST_SV
`define X2P_BACKPRESSURE_TEST_SV

class x2p_backpressure_test extends x2p_base_test;
  `uvm_component_utils(x2p_backpressure_test)

  protected svt_axi_vif test_axi_vif;
  protected virtual svt_apb_if test_apb_vif;

  localparam int NUM_SLAVES = x2p_burst_seq_base::NUM_APB_SLAVES;
  localparam int EXPECTED_AXI = 2 * NUM_SLAVES;
  localparam int EXPECTED_APB = 4 * NUM_SLAVES;

  protected bit [NUM_SLAVES-1:0] saw_apb_write_stall;
  protected bit [NUM_SLAVES-1:0] saw_apb_read_stall;
  protected bit saw_b_stall;
  protected bit saw_r_stall;

  function new(string name = "x2p_backpressure_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  protected task watch_apb_stalls();
    forever begin
      @(posedge test_apb_vif.pclk);
      if (test_apb_vif.presetn === 1'b1 &&
          test_apb_vif.penable === 1'b1) begin
        for (int ps = 0; ps < NUM_SLAVES; ps++) begin
          if (test_apb_vif.psel[ps] === 1'b1 &&
              test_apb_vif.pready[ps] === 1'b0) begin
            if (test_apb_vif.pwrite === 1'b1)
              saw_apb_write_stall[ps] = 1'b1;
            else if (test_apb_vif.pwrite === 1'b0)
              saw_apb_read_stall[ps] = 1'b1;
          end
        end
      end
    end
  endtask

  protected task watch_axi_stalls();
    forever begin
      @(posedge test_axi_vif.common_aclk);
      if (test_axi_vif.master_if[0].aresetn === 1'b1) begin
        if (test_axi_vif.master_if[0].bvalid === 1'b1 &&
            test_axi_vif.master_if[0].bready === 1'b0)
          saw_b_stall = 1'b1;
        if (test_axi_vif.master_if[0].rvalid === 1'b1 &&
            test_axi_vif.master_if[0].rready === 1'b0)
          saw_r_stall = 1'b1;
      end
    end
  endtask

  virtual task run_phase(uvm_phase phase);
    x2p_backpressure_seq seq;

    if (!uvm_config_db#(svt_axi_vif)::get(this, "env.scb", "scb_axi_vif", test_axi_vif) || test_axi_vif == null)
      `uvm_fatal("X2P_TEST_VIF", "Missing scb_axi_vif for x2p_backpressure_test")
    if (!uvm_config_db#(virtual svt_apb_if)::get(this, "env.scb", "scb_apb_vif", test_apb_vif) || test_apb_vif == null)
      `uvm_fatal("X2P_TEST_VIF", "Missing scb_apb_vif for x2p_backpressure_test")

    phase.raise_objection(this);
    env.scb.min_axi_transactions = EXPECTED_AXI;
    env.scb.check_memory_readback = 1'b1;

    fork
      super.run_phase(phase);
      begin
        fork : reset_wait
          begin
            wait (test_axi_vif.master_if[0].aresetn === 1'b1 &&
                  test_apb_vif.presetn === 1'b1);
            @(posedge test_axi_vif.common_aclk);
          end
          begin
            #1ms;
            `uvm_fatal("X2P_RESET_TIMEOUT", "Both resets must be released")
          end
        join_any
        disable reset_wait;

        seq = x2p_backpressure_seq::type_id::create("seq");
        seq.scan_all_slaves = 1'b1;

        uvm_config_db#(int)::set(this, "", "x2p_apb_wait_cycles", 3);
        fork : watch_traffic
          watch_apb_stalls();
          watch_axi_stalls();
          seq.start(env.axi_env.axi_system_env.master[0].sequencer);
        join_any
        disable watch_traffic;
        uvm_config_db#(int)::set(this, "", "x2p_apb_wait_cycles", -1);

        phase.drop_objection(this);
      end
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);

    for (int ps = 0; ps < NUM_SLAVES; ps++) begin
      if (!saw_apb_write_stall[ps] || !saw_apb_read_stall[ps]) begin
        `uvm_error("X2P_BACKPRESSURE_APB",
          $sformatf("PS%0d observed stall: write=%0b read=%0b",
                    ps, saw_apb_write_stall[ps], saw_apb_read_stall[ps]))
      end
    end

    if (!saw_b_stall || !saw_r_stall) begin
      `uvm_error("X2P_BACKPRESSURE_AXI",
        $sformatf("Observed AXI stall: B=%0b R=%0b",
                  saw_b_stall, saw_r_stall))
    end

    if (env.scb.axi_completed != EXPECTED_AXI ||
        env.scb.checked_apb_count != EXPECTED_APB) begin
      `uvm_error("X2P_BACKPRESSURE_COUNT",
        $sformatf("Expected AXI=%0d APB=%0d; observed AXI=%0d APB=%0d",
                  EXPECTED_AXI, EXPECTED_APB,
                  env.scb.axi_completed, env.scb.checked_apb_count))
    end
  endfunction
endclass

`endif
