`ifndef X2P_APB_WR_RD_TEST_SV
`define X2P_APB_WR_RD_TEST_SV

class x2p_apb_wr_rd_test extends x2p_base_test;
  `uvm_component_utils(x2p_apb_wr_rd_test)

  int unsigned expected_count;

  function new(string name = "x2p_apb_wr_rd_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  protected task wait_for_bus_reset_release();
    fork : reset_timeout
      begin
        wait (env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
              env.scb.apb_vif.presetn === 1'b1);
        // Let both clock domains sample reset deasserted before AXI stimulus.
        fork
          @(posedge env.scb.axi_vif.common_aclk);
          @(posedge env.scb.apb_vif.pclk);
        join
        if (env.scb.axi_vif.master_if[0].aresetn !== 1'b1 ||
            env.scb.apb_vif.presetn !== 1'b1)
          `uvm_fatal("X2P_T1_RESET", "Reset asserted again before T1 traffic")
      end
      begin
        #1ms;
        `uvm_fatal("X2P_T1_RESET_TIMEOUT", "Both buses must exit reset before T1 traffic")
      end
    join_any
    disable reset_timeout;
    `uvm_info("X2P_T1_READY", "AXI and APB clocks have sampled reset released", UVM_LOW)
  endtask

  virtual task run_phase(uvm_phase phase);
    x2p_apb_wr_rd_seq seq;

    phase.raise_objection(this);
    foreach (env.scb.slave_base[port])
      if (env.scb.slave_enabled[port])
        expected_count += 2;
    if (expected_count == 0)
      `uvm_fatal("X2P_T1_CFG", "Enable at least one APB slave")

    env.scb.min_axi_transactions = expected_count;
    env.scb.check_memory_readback = 1'b1;

    fork
      super.run_phase(phase);
      begin
        wait_for_bus_reset_release();

        foreach (env.scb.slave_base[port]) begin
          if (!env.scb.slave_enabled[port])
            continue;
          seq = x2p_apb_wr_rd_seq::type_id::create($sformatf("seq_ps%0d", port));
          seq.access_addr = env.scb.slave_base[port];
          `uvm_info("X2P_T1_TARGET",
            $sformatf("PS%0d addr=0x%08h", port, seq.access_addr), UVM_LOW)
          seq.start(env.axi_env.axi_system_env.master[0].sequencer);
        end
        phase.drop_objection(this);
      end
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    if (env.scb.axi_completed != expected_count ||
        env.scb.checked_apb_count != expected_count)
      `uvm_error("X2P_T1_COUNT",
        $sformatf("Expected AXI=APB=%0d, observed AXI=%0d APB=%0d",
          expected_count, env.scb.axi_completed, env.scb.checked_apb_count))
  endfunction
endclass

`endif
