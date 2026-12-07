`ifndef X2P_BURST_FIXED_TEST_SV
`define X2P_BURST_FIXED_TEST_SV

class x2p_burst_fixed_test extends x2p_base_test;
  `uvm_component_utils(x2p_burst_fixed_test)

  protected int unsigned expected_axi;
  protected int unsigned expected_apb;

  function new(string name = "x2p_burst_fixed_test", uvm_component parent = null);
    super.new(name, parent);
    expected_axi = 4096;
    expected_apb = 43520;
  endfunction

  virtual task run_phase(uvm_phase phase);
    x2p_burst_fixed_seq seq;

    phase.raise_objection(this);
    env.scb.min_axi_transactions = expected_axi;

    fork
      super.run_phase(phase);
      begin
        fork
          begin
            fork
              begin
                wait (env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
                      env.scb.apb_vif.presetn === 1'b1);
                @(posedge env.scb.axi_vif.common_aclk);
              end
              begin
                #1ms;
                `uvm_fatal("X2P_RESET_TIMEOUT", "Both bus resets must be released")
              end
            join_any
            disable fork;
          end
        join

        // Let the scoreboard create any readback state from observed writes.
        env.scb.check_memory_readback = 1;
        seq = x2p_burst_fixed_seq::type_id::create("seq");
        seq.scan_all_slaves = 1;
        seq.start(env.axi_env.axi_system_env.master[0].sequencer);
        phase.drop_objection(this);
      end
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    if (env.scb.axi_completed != expected_axi ||
        env.scb.checked_apb_count != expected_apb)
      `uvm_error("X2P_TRANSFER_COUNT",
        $sformatf("AXI expected=%0d observed=%0d, APB expected=%0d observed=%0d",
                  expected_axi, env.scb.axi_completed,
                  expected_apb, env.scb.checked_apb_count))
  endfunction
endclass

`endif
