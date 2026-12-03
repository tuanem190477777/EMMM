`ifndef X2P_DECODE_ERR_TEST_SV
`define X2P_DECODE_ERR_TEST_SV

class x2p_decode_ir_seq extends
    uvm_sequence #(apb_master_pkg::apb_master_transaction);
  `uvm_object_utils(x2p_decode_ir_seq)

  bit wr;
  bit [31:0] wdata;
  logic [31:0] rdata;

  function new(string name = "x2p_decode_ir_seq");
    super.new(name);
  endfunction

  virtual task body();
    apb_master_pkg::apb_master_transaction tr;
    tr = apb_master_pkg::apb_master_transaction::type_id::create("tr");
    start_item(tr);
    tr.addr = 32'h0000_0080;
    tr.rw = wr;
    tr.wdata = wdata;
    if (wr)
      tr.strb = 4'b1111;
    else
      tr.strb = 4'b0000;
    finish_item(tr);
    if (tr.slverr !== 1'b0)
      `uvm_fatal("X2P_DECODE_IR_APB", "IR access failed")
    rdata = tr.rdata;
  endtask
endclass

class x2p_decode_err_test extends x2p_base_test;
  `uvm_component_utils(x2p_decode_err_test)

  apb_master_pkg::apb_master_env m_env;
  virtual apb_master_if reg_vif;
  bit [31:0] unmapped_addr;
  string irq_path;
  int irq_active;
  svt_axi_transaction::resp_type_enum decode_error;

  function new(string name = "x2p_decode_err_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    m_env = apb_master_pkg::apb_master_env::type_id::create("m_env", this);
  endfunction

  protected task access_ir(bit wr, bit [31:0] value, output logic [31:0] observed);
    x2p_decode_ir_seq seq;
    seq = x2p_decode_ir_seq::type_id::create("ir_access");
    seq.wr = wr;
    seq.wdata = value;
    seq.start(m_env.m_agent.sqr);
    observed = seq.rdata;
    // item_done may precede the driver's return to idle.
    do @(negedge reg_vif.PClk_reg);
    while (reg_vif.PSel_reg !== 1'b0 || reg_vif.PEnable_reg !== 1'b0);
  endtask

  protected function void check_irq(bit asserted);
    uvm_hdl_data_t sample;
    bit expected;
    expected = asserted ? irq_active[0] : !irq_active[0];
    if (!uvm_hdl_read(irq_path, sample))
      `uvm_fatal("X2P_DECODE_IRQ_PATH", $sformatf("Cannot read IRQ at %s", irq_path))
    if (sample[0] !== expected)
      `uvm_error("X2P_DECODE_IRQ",
        $sformatf("IRQ %s expected=%b actual=%b", irq_path, expected, sample[0]))
  endfunction

  protected task check_ir(bit mask, bit status);
    logic [31:0] observed;
    access_ir(1'b0, '0, observed);
    if (observed[0] !== mask || observed[8] !== status)
      `uvm_error("X2P_DECODE_IR",
        $sformatf("Expected IntrMask=%b DecErrIntr=%b, IR=0x%08h",
                  mask, status, observed))
  endtask

  protected task run_decode_cases();
    logic [31:0] original_ir, unused_data;
    bit [31:0] clear_value, recovery_addr;
    bit have_recovery;
    x2p_decode_err_seq seq;

    wait (env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
          env.scb.apb_vif.presetn === 1'b1);

    if (m_env.m_agent == null || m_env.m_agent.sqr == null)
      `uvm_fatal("X2P_DECODE_CFG", "Missing active APB register sequencer")
    if (!uvm_config_db#(virtual apb_master_if)::get(m_env.m_agent.sqr, "", "vif", reg_vif) ||
        reg_vif == null)
      `uvm_fatal("X2P_DECODE_CFG", "Missing APB register interface")

    foreach (env.scb.slave_base[port]) begin
      if (env.scb.slave_enabled[port]) begin
        if (unmapped_addr >= env.scb.slave_base[port] &&
            unmapped_addr - env.scb.slave_base[port] < env.scb.window_bytes[port])
          `uvm_fatal("X2P_DECODE_CFG",
            $sformatf("Address 0x%08h is mapped to PS%0d", unmapped_addr, port))
        if (!have_recovery) begin
          recovery_addr = env.scb.slave_base[port];
          have_recovery = 1'b1;
        end
      end
    end
    if (!have_recovery)
      `uvm_fatal("X2P_DECODE_CFG", "Recovery requires an enabled APB window")

    access_ir(1'b0, '0, original_ir);
    if ($isunknown(original_ir[1:0]))
      `uvm_fatal("X2P_DECODE_IR", "Cannot preserve unknown IR configuration bits")

    for (int mask = 0; mask < 2; mask++) begin
      clear_value = 32'h0000_0100;
      clear_value[1] = original_ir[1];
      clear_value[0] = mask[0];

      for (int dir = 0; dir < 2; dir++) begin
        access_ir(1'b1, clear_value, unused_data);
        access_ir(1'b0, '0, unused_data);
        if ({unused_data[8], unused_data[1:0]} !== {1'b0, clear_value[1:0]})
          `uvm_fatal("X2P_DECODE_CFG", $sformatf("IR setup failed: read 0x%08h", unused_data))
        check_irq(1'b0);

        seq = x2p_decode_err_seq::type_id::create("unmapped");
        seq.unmapped_addr = unmapped_addr;
        seq.write_access = dir[0];
        seq.expected_error = decode_error;
        seq.start(env.axi_env.axi_system_env.master[0].sequencer);

        // Update the expected status before the first post-error register read.
        m_env.m_sb.expect_decode_error();
        check_ir(mask[0], 1'b1);
        check_irq(mask[0]);
        access_ir(1'b1, clear_value, unused_data);
        check_ir(mask[0], 1'b0);
        check_irq(1'b0);
      end
    end

    // Restore the original RW bits and leave decode status clear.
    access_ir(1'b1, {30'b0, original_ir[1:0]}, unused_data);
    access_ir(1'b0, '0, unused_data);
    if (unused_data[1:0] !== original_ir[1:0])
      `uvm_fatal("X2P_DECODE_CFG", "IR restore failed before recovery")
    seq = x2p_decode_err_seq::type_id::create("recovery");
    seq.recovery = 1'b1;
    seq.access_addr = recovery_addr;
    seq.start(env.axi_env.axi_system_env.master[0].sequencer);
  endtask

  virtual task run_phase(uvm_phase phase);
    string response_name;

    phase.raise_objection(this);
    if (!$value$plusargs("X2P_UNMAPPED_ADDR=%h", unmapped_addr) ||
        unmapped_addr[1:0] != 2'b00)
      `uvm_fatal("X2P_DECODE_CFG", "Supply word-aligned +X2P_UNMAPPED_ADDR")
    if (!$value$plusargs("X2P_DECODE_RESP=%s", response_name))
      `uvm_fatal("X2P_DECODE_CFG", "Supply +X2P_DECODE_RESP from the DUT spec")
    case (response_name)
      "SLVERR": decode_error = svt_axi_transaction::SLVERR;
      "DECERR": decode_error = svt_axi_transaction::DECERR;
      default: `uvm_fatal("X2P_DECODE_CFG", "Expected SLVERR or DECERR")
    endcase
    if (!$value$plusargs("X2P_IRQ_PATH=%s", irq_path) || !uvm_hdl_check_path(irq_path))
      `uvm_fatal("X2P_DECODE_CFG", "Supply an accessible +X2P_IRQ_PATH")
    if (!$value$plusargs("X2P_IRQ_ACTIVE=%d", irq_active) ||
        !(irq_active inside {0, 1}))
      `uvm_fatal("X2P_DECODE_CFG", "Supply +X2P_IRQ_ACTIVE=0 or 1 from the DUT spec")

    env.scb.min_axi_transactions = 6;
    env.scb.check_memory_readback = 1'b1;
    env.scb.set_decode_response(decode_error);
    fork
      super.run_phase(phase);
      begin
        fork : decode_trial
          run_decode_cases();
          begin
            #1ms;
            `uvm_fatal("X2P_DECODE_TIMEOUT", "T14 did not complete")
          end
        join_any
        disable decode_trial;
        phase.drop_objection(this);
      end
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    if (env.scb.axi_completed != 6 || env.scb.checked_apb_count != 2)
      `uvm_error("X2P_DECODE_COUNT",
        $sformatf("Expected AXI=6 APB=2, observed AXI=%0d APB=%0d",
                  env.scb.axi_completed, env.scb.checked_apb_count))
  endfunction
endclass

`endif
