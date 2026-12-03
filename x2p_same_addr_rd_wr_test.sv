`ifndef X2P_SAME_ADDR_RD_WR_TEST_SV
`define X2P_SAME_ADDR_RD_WR_TEST_SV

class x2p_same_addr_rd_wr_test extends x2p_base_test;
  `uvm_component_utils(x2p_same_addr_rd_wr_test)

  localparam int PORT_COUNT = 32;
  bit pair_issued[PORT_COUNT];
  bit pair_write_done[PORT_COUNT];
  bit pair_read_started[PORT_COUNT];

  function new(string name = "x2p_same_addr_rd_wr_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  // Spec 5.3 applies when both address commands are issued together.
  protected task watch_axi_issue();
    bit aw_valid, ar_valid, prev_aw, prev_ar;
    logic [31:0] aw_addr, ar_addr;

    forever begin
      @(posedge env.scb.axi_vif.common_aclk);
      if (env.scb.axi_vif.master_if[0].aresetn !== 1'b1) begin
        prev_aw = 0;
        prev_ar = 0;
        continue;
      end

      aw_valid = (env.scb.axi_vif.master_if[0].awvalid === 1'b1 &&
                  env.scb.axi_vif.master_if[0].awid === 8'h28);
      ar_valid = (env.scb.axi_vif.master_if[0].arvalid === 1'b1 &&
                  env.scb.axi_vif.master_if[0].arid === 8'h39);

      if ((aw_valid && !prev_aw) || (ar_valid && !prev_ar)) begin
        aw_addr = env.scb.axi_vif.master_if[0].awaddr[31:0];
        ar_addr = env.scb.axi_vif.master_if[0].araddr[31:0];
        `uvm_info("X2P_T13_ISSUE",
          $sformatf("new AW=%b addr=%08h ready=%b, new AR=%b addr=%08h ready=%b",
            aw_valid && !prev_aw, aw_addr, env.scb.axi_vif.master_if[0].awready,
            ar_valid && !prev_ar, ar_addr, env.scb.axi_vif.master_if[0].arready),
          UVM_LOW)

        if (aw_valid && !prev_aw && ar_valid && !prev_ar &&
            !$isunknown({aw_addr, ar_addr}) && aw_addr == ar_addr) begin
          for (int port = 0; port < PORT_COUNT; port++) begin
            if (env.scb.slave_enabled[port] && aw_addr == env.scb.slave_base[port]) begin
              pair_issued[port] = 1'b1;
              `uvm_info("X2P_T13_PAIR",
                $sformatf("PS%0d AW and AR issued together at addr=%08h", port, aw_addr),
                UVM_LOW)
            end
          end
        end
      end
      prev_aw = aw_valid;
      prev_ar = ar_valid;
    end
  endtask

  // The preload has already responded when the pair is issued.
  // The first APB read after issue is the paired read.
  protected task check_apb_order();
    forever begin
      @(posedge env.scb.apb_vif.pclk);
      if (env.scb.apb_vif.presetn !== 1'b1)
        continue;

      for (int port = 0; port < PORT_COUNT; port++) begin
        if (!pair_issued[port] || pair_read_started[port] ||
            env.scb.apb_vif.psel[port] !== 1'b1)
          continue;

        if (env.scb.apb_vif.penable === 1'b1 &&
            env.scb.apb_vif.pready[port] === 1'b1 &&
            env.scb.apb_vif.pwrite === 1'b1) begin
          pair_write_done[port] = 1'b1;
        end

        if (env.scb.apb_vif.penable === 1'b0 &&
            env.scb.apb_vif.pwrite === 1'b0) begin
          pair_read_started[port] = 1'b1;
          if (!pair_write_done[port])
            `uvm_error("X2P_T13_WRITE_PRIORITY",
              $sformatf("Spec 5.3: PS%0d started APB read before the paired write completed",
                        port))
          else
            `uvm_info("X2P_T13_WRITE_PRIORITY",
              $sformatf("PS%0d paired APB write completed before APB read", port), UVM_LOW)
        end
      end
    end
  endtask

  virtual task run_phase(uvm_phase phase);
    x2p_same_addr_rd_wr_seq seq;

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
        // The T13 checker above handles simultaneous issue and APB order.
        env.scb.require_same_addr_pair = 1'b0;
        env.scb.min_axi_transactions = 128;
        seq = x2p_same_addr_rd_wr_seq::type_id::create("seq");
        fork : run_t13
          watch_axi_issue();
          check_apb_order();
          seq.start(env.axi_env.axi_system_env.master[0].sequencer);
        join_any
        disable run_t13;
        phase.drop_objection(this);
      end
    join
  endtask
  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    for (int port = 0; port < PORT_COUNT; port++) begin
      if (!env.scb.slave_enabled[port])
        continue;
      if (!pair_issued[port])
        `uvm_error("X2P_T13_MISSING_PAIR",
          $sformatf("PS%0d never issued AW and AR together at the same address", port))
      else if (!pair_read_started[port] || !pair_write_done[port])
        `uvm_error("X2P_T13_INCOMPLETE_PAIR",
          $sformatf("PS%0d incomplete APB pair: write_done=%b read_started=%b",
                    port, pair_write_done[port], pair_read_started[port]))
    end
    if (env.scb.axi_completed != 128 || env.scb.checked_apb_count != 128)
      `uvm_error("X2P_SAME_ADDR_COUNT",
        $sformatf("Expected AXI=128 APB=128, observed AXI=%0d APB=%0d",
                  env.scb.axi_completed, env.scb.checked_apb_count))
  endfunction
endclass

`endif
