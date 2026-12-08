`ifndef X2P_ID_ASSOC_TEST_SV
`define X2P_ID_ASSOC_TEST_SV

class x2p_id_assoc_test extends x2p_base_test;
  `uvm_component_utils(x2p_id_assoc_test)

  function new(string name = "x2p_id_assoc_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    x2p_id_assoc_seq seq;

    phase.raise_objection(this);

    fork
      super.run_phase(phase);
      begin
        fork : wait_for_bus_reset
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
        disable wait_for_bus_reset;

        // Check readback against the reference model.
        env.scb.check_memory_readback = 1;
        seq = x2p_id_assoc_seq::type_id::create("seq");
        seq.axi_vif = env.scb.axi_vif;
        seq.start(env.axi_env.axi_system_env.master[0].sequencer);
        phase.drop_objection(this);
      end
    join
  endtask

endclass

`endif
