`ifndef X2P_RESET_IDLE_TEST_SV
`define X2P_RESET_IDLE_TEST_SV

class x2p_reset_idle_ir_seq extends
    uvm_sequence #(apb_master_pkg::apb_master_transaction);
  `uvm_object_utils(x2p_reset_idle_ir_seq)

  localparam bit [31:0] IR_ADDR = 32'h0000_0080;

  bit write_en;
  bit [31:0] write_data;
  logic [31:0] read_data;

  function new(string name = "x2p_reset_idle_ir_seq");
    super.new(name);
  endfunction

  virtual task body();
    apb_master_pkg::apb_master_transaction tr;

    tr = apb_master_pkg::apb_master_transaction::type_id::create("tr");
    start_item(tr);
    tr.addr = IR_ADDR;
    tr.rw = write_en;
    tr.wdata = write_data;
    if (write_en)
      tr.strb = 4'b1111;
    else
      tr.strb = 4'b0000;
    finish_item(tr);

    // The Lab 1 driver updates the request before calling item_done().
    if (tr.slverr !== 1'b0)
      `uvm_fatal("X2P_RESET_IR_APB",
        $sformatf("IR access failed at addr=0x%08h write=%0b", IR_ADDR, write_en))
    read_data = tr.rdata;
  endtask
endclass

class x2p_reset_idle_smoke_seq extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_reset_idle_smoke_seq)

  function new(string name = "x2p_reset_idle_smoke_seq");
    super.new(name);
  endfunction

  virtual task body();
    write_then_read(32'hA400_0000, 4, INCR, 1, 8'h21, 8'h42);
  endtask
endclass

class x2p_reset_idle_test extends x2p_base_test;
  `uvm_component_utils(x2p_reset_idle_test)

  apb_master_pkg::apb_master_env m_env;

  function new(string name = "x2p_reset_idle_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    m_env = apb_master_pkg::apb_master_env::type_id::create("m_env", this);
  endfunction

  protected task check_reset_idle();
    virtual apb_master_if reg_vif;
    uvm_event reset_request, reset_done;
    x2p_reset_idle_ir_seq read_before, write_mask, read_before_reset, read_after;
    x2p_reset_idle_smoke_seq smoke;

    if (m_env.m_agent == null || m_env.m_agent.sqr == null)
      `uvm_fatal("X2P_RESET_IR_SQR", "The APB register agent needs an active sequencer")

    if (!uvm_config_db#(virtual apb_master_if)::get(m_env.m_agent.sqr, "", "vif", reg_vif) ||
        reg_vif == null)
      `uvm_fatal("X2P_RESET_IR_VIF", "Missing APB register vif under uvm_test_top.m_env")

    reset_request = uvm_event_pool::get_global("x2p_reset_request");
    reset_done = uvm_event_pool::get_global("x2p_reset_done");

    wait (env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
          env.scb.apb_vif.presetn === 1'b1 &&
          reg_vif.PResetn_reg === 1'b1);

    read_before = x2p_reset_idle_ir_seq::type_id::create("read_before");
    read_before.start(m_env.m_agent.sqr);

    write_mask = x2p_reset_idle_ir_seq::type_id::create("write_mask");
    write_mask.write_en = 1'b1;
    // Preserve IntrMask[0], clear SlvErrMask[1], and write 0 to W1C bit 8.
    write_mask.write_data = {31'b0, read_before.read_data[0]};
    write_mask.start(m_env.m_agent.sqr);

    read_before_reset = x2p_reset_idle_ir_seq::type_id::create("read_before_reset");
    read_before_reset.start(m_env.m_agent.sqr);
    if (read_before_reset.read_data[1] !== 1'b0)
      `uvm_error("X2P_RESET_IR_PRE",
        $sformatf("Expected SlvErrMask=0 before reset, IR=0x%08h",
                  read_before_reset.read_data))

    // The driver drops PSEL and PENABLE after item_done().
    wait (reg_vif.PSel_reg === 1'b0 && reg_vif.PEnable_reg === 1'b0);
    reset_request.trigger();
    wait (env.scb.axi_vif.master_if[0].aresetn === 1'b0 &&
          env.scb.apb_vif.presetn === 1'b0 &&
          reg_vif.PResetn_reg === 1'b0);
    reset_done.wait_ptrigger();

    `uvm_info("X2P_RESET_ACK",
      $sformatf("reset_done: AXI=%b APB=%b APB_REG=%b",
        env.scb.axi_vif.master_if[0].aresetn,
        env.scb.apb_vif.presetn, reg_vif.PResetn_reg), UVM_LOW)
    // Wait for the reset release to reach every interface.
    wait (env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
          env.scb.apb_vif.presetn === 1'b1 &&
          reg_vif.PResetn_reg === 1'b1);
    `uvm_info("X2P_RESET_RELEASE", "AXI, APB and APB register resets released", UVM_LOW)
    env.scb.handle_reset("T11 idle reset complete", 1'b0);

    read_after = x2p_reset_idle_ir_seq::type_id::create("read_after");
    read_after.start(m_env.m_agent.sqr);
    `uvm_info("X2P_RESET_IR",
      $sformatf("IR before reset=0x%08h after reset=0x%08h",
                read_before_reset.read_data, read_after.read_data), UVM_LOW)
    if (read_after.read_data[1] !== 1'b1)
      `uvm_error("X2P_RESET_IR_POST",
        $sformatf("Expected SlvErrMask=1 after reset, IR=0x%08h", read_after.read_data))

    smoke = x2p_reset_idle_smoke_seq::type_id::create("smoke");
    smoke.start(env.axi_env.axi_system_env.master[0].sequencer);
  endtask

  virtual task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    env.scb.require_idle_reset = 1'b1;
    env.scb.check_memory_readback = 1'b1;
    env.scb.min_axi_transactions = 2;
    fork
      super.run_phase(phase);
      begin
        fork : reset_trial
          check_reset_idle();
          begin
            #1ms;
            `uvm_fatal("X2P_RESET_IDLE_TIMEOUT", "T11 did not complete APB access, reset, or AXI smoke")
          end
        join_any
        disable reset_trial;
        phase.drop_objection(this);
      end
    join
  endtask
endclass

`endif
