`ifndef X2P_ID_ASSOC_TEST_SV
`define X2P_ID_ASSOC_TEST_SV

`include "x2p_counted_test.svh"

class x2p_id_assoc_test extends x2p_counted_test;
  `uvm_component_utils(x2p_id_assoc_test)

  function new(string name = "x2p_id_assoc_test", uvm_component parent = null);
    super.new(name, parent);
    expected_axi = axi_apb_scoreboard::PORTS *
                   x2p_id_assoc_seq::REQUESTS_PER_SLAVE;
    expected_apb = expected_axi;
  endfunction

  virtual task run_traffic();
    x2p_id_assoc_seq seq;

    seq = x2p_id_assoc_seq::type_id::create("seq");
    seq.axi_vif = env.scb.axi_vif;
    seq.start(env.axi_env.axi_system_env.master[0].sequencer);
  endtask

endclass

`endif
