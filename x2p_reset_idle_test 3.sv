`ifndef X2P_RESET_IDLE_TEST_SV
`define X2P_RESET_IDLE_TEST_SV

class x2p_reset_idle_reg_seq extends
    uvm_sequence #(apb_master_pkg::apb_master_transaction);
  `uvm_object_utils(x2p_reset_idle_reg_seq)

  bit [31:0] reg_addr;

  bit write_en;
  bit [31:0] write_data;
  logic [31:0] read_data;

  function new(string name = "x2p_reset_idle_reg_seq");
    super.new(name);
  endfunction

  virtual task body();
    apb_master_pkg::apb_master_transaction tr;

    tr = apb_master_pkg::apb_master_transaction::type_id::create("tr");
    start_item(tr);
    tr.addr = reg_addr;
    tr.rw = write_en;
    tr.wdata = write_data;
    if (write_en)
      tr.strb = 4'b1111;
    else
      tr.strb = 4'b0000;
    finish_item(tr);

    // The Lab 1 driver updates the request before calling item_done().
    if (tr.slverr !== 1'b0)
      `uvm_fatal("X2P_RESET_REG_APB",
        $sformatf("Register access failed at addr=0x%08h write=%0b", reg_addr, write_en))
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

  localparam int BAM_COUNT = 32;
  localparam bit [31:0] BAM0_RW_MASK  = 32'hFFF0_FFC1;
  localparam bit [31:0] BAMSN_RW_MASK = 32'hFFFF_FFE1;
  localparam bit [31:0] IR_ADDR       = 32'h0000_0080;
  localparam bit [31:0] IR_RW_MASK    = 32'h0000_0003;
  localparam bit [31:0] IR_RESET      = 32'h0000_0002;
  localparam bit [31:0] FEATURE1_ADDR = 32'h0000_0084;
  localparam bit [31:0] FEATURE1_RESET = 32'h0000_0801;
  localparam bit [31:0] FEATURE2_ADDR  = 32'h0000_0088;
  localparam bit [31:0] FEATURE2_RESET = 32'h0010_4082;
  localparam bit [31:0] REVISION_ADDR  = 32'h0000_0090;
  localparam bit [31:0] REVISION_RESET = 32'h0001_0401;

  apb_master_pkg::apb_master_env m_env;

  function new(string name = "x2p_reset_idle_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    m_env = apb_master_pkg::apb_master_env::type_id::create("m_env", this);
  endfunction

  // Match the Lab 1 BAM hardware configuration table.
  protected function bit [31:0] bam_reset(int index);
    if (index < 27)
      return 32'hA400_0021 + index * 32'h0010_0000;
    return 32'h99B0_0021 + (index - 27) * 32'h0010_0000;
  endfunction

  protected task access_reg(bit [31:0] addr, bit wr,
                            bit [31:0] data, output logic [31:0] observed);
    x2p_reset_idle_reg_seq seq;
    seq = x2p_reset_idle_reg_seq::type_id::create("reg_access");
    seq.reg_addr = addr;
    seq.write_en = wr;
    seq.write_data = data;
    seq.start(m_env.m_agent.sqr);
    observed = seq.read_data;
  endtask

  protected task write_and_check(bit [31:0] addr, bit [31:0] data,
                                 bit [31:0] mask);
    logic [31:0] observed;
    access_reg(addr, 1'b1, data, observed);
    access_reg(addr, 1'b0, '0, observed);
    if ((observed & mask) !== (data & mask))
      `uvm_error("X2P_RESET_REG_PRE",
        $sformatf("addr=0x%08h expected=0x%08h actual=0x%08h mask=0x%08h",
                  addr, data & mask, observed & mask, mask))
  endtask

  protected task check_default(bit [31:0] addr, bit [31:0] expected);
    logic [31:0] observed;
    access_reg(addr, 1'b0, '0, observed);
    if (observed !== expected)
      `uvm_error("X2P_RESET_REG_DEFAULT",
        $sformatf("addr=0x%08h expected=0x%08h actual=0x%08h",
                  addr, expected, observed))
    else
      `uvm_info("X2P_RESET_REG_DEFAULT",
        $sformatf("addr=0x%08h data=0x%08h PASS", addr, observed), UVM_LOW)
  endtask

  protected task check_reset_idle();
    virtual apb_master_if reg_vif;
    uvm_event reset_request, reset_done;
    bit [31:0] write_mask, write_data;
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

    for (int index = 0; index < BAM_COUNT; index++) begin
      if (index == 0)
        write_mask = BAM0_RW_MASK;
      else
        write_mask = BAMSN_RW_MASK;
      // Change Addr_Msk[0] while keeping the base and size settings.
      write_data = (bam_reset(index) ^ 32'h0000_0001) & write_mask;
      write_and_check(4 * index, write_data, write_mask);
    end
    // Clear RW fields and write 0 to the W1C bit.
    write_and_check(IR_ADDR, 32'h0000_0000, IR_RW_MASK);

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

    for (int index = 0; index < BAM_COUNT; index++)
      check_default(4 * index, bam_reset(index));
    check_default(IR_ADDR, IR_RESET);
    check_default(FEATURE1_ADDR, FEATURE1_RESET);
    check_default(FEATURE2_ADDR, FEATURE2_RESET);
    check_default(REVISION_ADDR, REVISION_RESET);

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
