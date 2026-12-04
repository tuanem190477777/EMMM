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
  localparam bit [31:0] UNMAPPED_ADDR = 32'h0000_1000;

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

  protected task run_decode_cases();
    logic [31:0] ir;
    bit saw_status_set;
    x2p_decode_err_seq seq;

    if (!uvm_config_db#(virtual apb_master_if)::get(m_env.m_agent.sqr, "", "vif", reg_vif) ||
        reg_vif == null)
      `uvm_fatal("T14_CFG", "Missing APB register interface")

    wait (reg_vif.PResetn_reg === 1'b1 &&
          env.scb.axi_vif.master_if[0].aresetn === 1'b1 &&
          env.scb.apb_vif.presetn === 1'b1);

    foreach (env.scb.slave_base[p])
      if (env.scb.slave_enabled[p] && UNMAPPED_ADDR >= env.scb.slave_base[p] &&
          UNMAPPED_ADDR - env.scb.slave_base[p] < env.scb.window_bytes[p])
        `uvm_fatal("T14_CFG", "0x1000 is mapped in this configuration")

    access_ir(1, 32'h0, ir);
    access_ir(0, '0, ir);
    if (ir !== 32'h0)
      `uvm_fatal("T14_CFG", $sformatf("Before AXI: expected IR=0x00, got %08h", ir))

    seq = x2p_decode_err_seq::type_id::create("unmapped_write");
    seq.unmapped_addr = UNMAPPED_ADDR;
    seq.write_access = 1;
    seq.expected_error = svt_axi_transaction::DECERR;
    seq.start(env.axi_env.axi_system_env.master[0].sequencer);

    m_env.m_sb.expect_decode_error();
    access_ir(0, '0, ir);
    saw_status_set = (ir[8] === 1'b1);
    if (!saw_status_set)
      `uvm_error("T14_STATUS", $sformatf("After unmapped write: expected IR[8]=1, IR=%08h", ir))

    access_ir(1, 32'h100, ir);
    access_ir(0, '0, ir);
    if (ir !== 32'h0)
      `uvm_error("T14_CLEAR", $sformatf("After W1C: expected IR=0x00, got %08h", ir))
    else if (saw_status_set)
      `uvm_info("T14_CLEAR", "W1C verified: IR[8] changed from 1 to 0", UVM_LOW)
    else
      `uvm_info("T14_CLEAR", "IR[8] reads 0; W1C transition unverified because no set was observed", UVM_LOW)
  endtask

  virtual task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    env.scb.min_axi_transactions = 1;
    env.scb.set_decode_response(svt_axi_transaction::DECERR);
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
    if (env.scb.axi_completed != 1 || env.scb.checked_apb_count != 0)
      `uvm_error("X2P_DECODE_COUNT",
        $sformatf("Expected AXI=1 APB=0, observed AXI=%0d APB=%0d",
                  env.scb.axi_completed, env.scb.checked_apb_count))
  endfunction
endclass

`endif
