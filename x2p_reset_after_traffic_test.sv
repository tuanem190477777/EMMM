`ifndef X2P_RESET_AFTER_TRAFFIC_TEST_SV
`define X2P_RESET_AFTER_TRAFFIC_TEST_SV

class x2p_reset_after_traffic_test extends x2p_base_test;
  `uvm_component_utils(x2p_reset_after_traffic_test)

  localparam int RESET_ROUNDS = 4;
  localparam int TRANSFERS_PER_BATCH = 64;

  function new(string name = "x2p_reset_after_traffic_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    x2p_reset_after_traffic_seq traffic;
    uvm_event reset_request, reset_done;

    reset_request = uvm_event_pool::get_global("x2p_reset_request");
    reset_done = uvm_event_pool::get_global("x2p_reset_done");
    env.scb.require_idle_reset = 1'b1;
    env.scb.min_axi_transactions = (RESET_ROUNDS + 1) * TRANSFERS_PER_BATCH;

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
        // The first batch runs before reset. Each later batch checks recovery.
        for (int batch = 0; batch <= RESET_ROUNDS; batch++) begin
          traffic = x2p_reset_after_traffic_seq::type_id::create(
            $sformatf("traffic_%0d", batch));
          traffic.data_pattern = 32'h12C0_FF00 ^ (32'h0101_0100 * batch);
          traffic.first_id = 8'h10 + 8'(batch * 64);
          traffic.start(env.axi_env.axi_system_env.master[0].sequencer);

          fork
            @(negedge env.scb.axi_vif.common_aclk);
            @(negedge env.scb.apb_vif.pclk);
          join
          if (env.scb.axi_completed != (batch + 1) * TRANSFERS_PER_BATCH ||
              env.scb.checked_apb_count != (batch + 1) * TRANSFERS_PER_BATCH)
            `uvm_fatal("T12_TRANSFER_COUNT",
              $sformatf("batch=%0d expected AXI/APB=%0d actual AXI=%0d APB=%0d",
                        batch, (batch + 1) * TRANSFERS_PER_BATCH,
                        env.scb.axi_completed, env.scb.checked_apb_count))

          if (batch == RESET_ROUNDS)
            break;

          `uvm_info("T12_RESET_ROUND",
            $sformatf("Runtime reset %0d/%0d after traffic completion",
                      batch + 1, RESET_ROUNDS), UVM_LOW)
          reset_request.trigger();
          fork : wait_runtime_reset
            begin
              fork
                begin
                  wait (env.scb.axi_vif.master_if[0].aresetn === 1'b0 &&
                        env.scb.apb_vif.presetn === 1'b0);
                end
                begin
                  reset_done.wait_ptrigger();
                end
              join
            end
            begin
              #1ms;
              `uvm_fatal("X2P_RESET_TIMEOUT", "Did not observe both resets low and receive reset completion")
            end
          join_any
          disable wait_runtime_reset;

          if (env.scb.axi_vif.master_if[0].aresetn !== 1'b1 ||
              env.scb.apb_vif.presetn !== 1'b1)
            `uvm_fatal("X2P_RESET_RELEASE", "Both resets must be high before AXI traffic")

          env.scb.handle_reset("T12 runtime reset complete");
          // The scoreboard remains active and reports traffic without a request.
          repeat (5) @(posedge env.scb.apb_vif.pclk);
        end
        phase.drop_objection(this);
      end
    join
  endtask
endclass

`endif
