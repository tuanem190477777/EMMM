`ifndef X2P_RESET_AFTER_TRAFFIC_TEST_SV
`define X2P_RESET_AFTER_TRAFFIC_TEST_SV

class x2p_reset_after_traffic_test extends x2p_base_test;
  `uvm_component_utils(x2p_reset_after_traffic_test)

  function new(string name = "x2p_reset_after_traffic_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    x2p_reset_after_traffic_seq before_reset, after_reset;
    uvm_event reset_request, reset_done;

    reset_request = uvm_event_pool::get_global("x2p_reset_request");
    reset_done = uvm_event_pool::get_global("x2p_reset_done");
    env.scb.require_idle_reset = 1'b1;
    env.scb.min_axi_transactions = 128;

    phase.raise_objection(this);
    fork
      super.run_phase(phase);
      begin
        fork : wait_initial_reset
          begin
            wait (env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
                  env.scb.apb_vif.presetn === 1'b1);
            @(posedge env.scb.axi_vif.common_aclk);
          end
          begin
            #1ms;
            `uvm_fatal("X2P_RESET_TIMEOUT", "Initial AXI/APB reset did not release")
          end
        join_any
        disable wait_initial_reset;

        env.scb.check_memory_readback = 1'b1;
        before_reset = x2p_reset_after_traffic_seq::type_id::create("before_reset");
        before_reset.data_pattern = 32'h12C0_FF00;
        before_reset.first_id = 8'h10;
        before_reset.start(env.axi_env.axi_system_env.master[0].sequencer);

        reset_request.trigger();
        fork : wait_runtime_reset
          begin
            reset_done.wait_ptrigger();
          end
          begin
            #1ms;
            `uvm_fatal("X2P_RESET_TIMEOUT", "top did not acknowledge the runtime reset")
          end
        join_any
        disable wait_runtime_reset;

        if (env.scb.axi_vif.master_if[0].aresetn !== 1'b1 ||
            env.scb.apb_vif.presetn !== 1'b1)
          `uvm_fatal("X2P_RESET_RELEASE", "Both resets must be high before AXI traffic")

        env.scb.handle_reset("T12 runtime reset complete");
        // The scoreboard remains active and reports traffic without a request.
        repeat (5) @(posedge env.scb.apb_vif.pclk);

        after_reset = x2p_reset_after_traffic_seq::type_id::create("after_reset");
        after_reset.data_pattern = 32'hED3F_00FF;
        after_reset.first_id = 8'h90;
        after_reset.start(env.axi_env.axi_system_env.master[0].sequencer);
        phase.drop_objection(this);
      end
    join
  endtask
endclass

`endif
