`ifndef X2P_WSTRB_TEST_SV
`define X2P_WSTRB_TEST_SV

class x2p_wstrb_test extends x2p_base_test;
  `uvm_component_utils(x2p_wstrb_test)

  protected svt_axi_vif test_axi_vif;
  protected virtual svt_apb_if test_apb_vif;

  protected int unsigned expected_axi;
  protected int unsigned expected_apb;

  function new(string name = "x2p_wstrb_test", uvm_component parent = null);
    super.new(name, parent);
    expected_axi = 92;
    expected_apb = 156;
  endfunction

  virtual task run_phase(uvm_phase phase);
    x2p_wstrb_seq seq;

    if (!uvm_config_db#(svt_axi_vif)::get(this, "env.scb", "scb_axi_vif", test_axi_vif) || test_axi_vif == null)
      `uvm_fatal("X2P_TEST_VIF", "Missing scb_axi_vif for x2p_wstrb_test")
    if (!uvm_config_db#(virtual svt_apb_if)::get(this, "env.scb", "scb_apb_vif", test_apb_vif) || test_apb_vif == null)
      `uvm_fatal("X2P_TEST_VIF", "Missing scb_apb_vif for x2p_wstrb_test")

    phase.raise_objection(this);
    env.scb.min_axi_transactions = expected_axi;

    fork
      super.run_phase(phase);
      begin
        fork
          begin
            fork
              begin
                wait (test_axi_vif.master_if[0].aresetn === 1'b1 &&
                      test_apb_vif.presetn === 1'b1);
                @(posedge test_axi_vif.common_aclk);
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
        env.scb.set_zero_strobe_policy(1'b0);
        env.scb.allow_optional_zero_strobe_words = 1'b1;

        seq = x2p_wstrb_seq::type_id::create("seq");
        seq.scan_all_slaves = 1'b0;
        seq.start(env.axi_env.axi_system_env.master[0].sequencer);
        phase.drop_objection(this);
      end
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    int unsigned omitted;

    super.check_phase(phase);
    omitted = env.scb.omitted_zero_strobe_words;

    if (env.scb.axi_completed != expected_axi ||
        omitted > 10 ||
        env.scb.checked_apb_count + omitted != expected_apb)
      `uvm_error("X2P_TRANSFER_COUNT",
        $sformatf("AXI expected=%0d observed=%0d, APB completed=%0d omitted_zero=%0d baseline=%0d",
                  expected_axi, env.scb.axi_completed,
                  env.scb.checked_apb_count, omitted, expected_apb))

    `uvm_info("X2P_WSTRB_SUMMARY",
      $sformatf("APB completed=%0d zero-strobe words omitted=%0d",
                env.scb.checked_apb_count, omitted), UVM_LOW)
  endfunction
endclass

`endif
