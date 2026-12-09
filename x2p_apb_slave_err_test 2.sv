`ifndef X2P_APB_SLAVE_ERR_TEST_SV
`define X2P_APB_SLAVE_ERR_TEST_SV

class x2p_slave_error_ir_seq extends
    uvm_sequence #(apb_master_pkg::apb_master_transaction);
  `uvm_object_utils(x2p_slave_error_ir_seq)

  bit wr;
  bit [31:0] wdata;
  logic [31:0] rdata;

  function new(string name = "x2p_slave_error_ir_seq");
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
      `uvm_fatal("X2P_SLVERR_IR_APB", "IR access failed")
    rdata = tr.rdata;
  endtask
endclass

class x2p_t15_access_seq extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_t15_access_seq)

  bit clean, wr;
  int bytes = 4;
  svt_axi_transaction::resp_type_enum expected_resp;

  function new(string name = "x2p_t15_access_seq");
    super.new(name);
  endfunction

  virtual task body();
    data_t payload[] = new[1];
    strobe_t strobes[] = new[1];
    payload[0] = 64'h0000_0000_9382_7100;
    strobes[0] = (bytes == 8) ? 8'hFF : 8'h0F;

    if (clean)
      write_then_read(access_addr, bytes, INCR, 1, 8'h93, 8'hA4);
    else if (wr)
      write_words(access_addr, bytes, INCR, 8'h71, payload, strobes, expected_resp);
    else
      read_words(access_addr, bytes, INCR, 1, 8'h82, expected_resp);
  endtask
endclass

class x2p_apb_slave_err_test extends x2p_base_test;
  `uvm_component_utils(x2p_apb_slave_err_test)

  protected svt_axi_vif test_axi_vif;
  protected virtual svt_apb_if test_apb_vif;

  localparam int PORT_COUNT = 32;
  bit split_enabled;
  bit saw_wait[2][2][2];
  int unsigned expected_axi, expected_apb;
  typedef svt_axi_transaction::resp_type_enum resp_t;
  apb_master_pkg::apb_master_env m_env;
  resp_t error_code;
  virtual apb_master_if reg_vif;

  function new(string name = "x2p_apb_slave_err_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    m_env = apb_master_pkg::apb_master_env::type_id::create("m_env", this);
  endfunction

  protected task access_ir(bit wr, bit [31:0] value, output logic [31:0] data);
    x2p_slave_error_ir_seq seq;
    seq = x2p_slave_error_ir_seq::type_id::create("ir_access");
    seq.wr = wr;
    seq.wdata = value;
    seq.start(m_env.m_agent.sqr);
    data = seq.rdata;
    do @(negedge reg_vif.PClk_reg);
    while (reg_vif.PSel_reg !== 1'b0 || reg_vif.PEnable_reg !== 1'b0);
  endtask

  protected task set_mask(bit mask_on, bit intr_mask);
    logic [31:0] data;
    access_ir(1'b1, {30'b0, mask_on, intr_mask}, data);
    access_ir(1'b0, '0, data);
    if (data[1:0] !== {mask_on, intr_mask})
      `uvm_fatal("X2P_SLVERR_MASK",
        $sformatf("Expected SlvErrMask=%b, IR=0x%08h", mask_on, data))
    env.scb.set_slave_error_policy(!mask_on, error_code);
  endtask

  protected task run_clean(int port);
    x2p_t15_access_seq seq;
    seq = x2p_t15_access_seq::type_id::create("clean");
    seq.clean = 1'b1;
    seq.bytes = split_enabled ? 8 : 4;
    seq.access_addr = env.scb.slave_base[port];
    seq.start(env.axi_env.axi_system_env.master[0].sequencer);
    expected_axi += 2;
    expected_apb += 2 * (seq.bytes / 4);
  endtask

  protected task drive_error(string path, bit enable);
    if (enable) begin
      if (!uvm_hdl_force(path, 1'b1))
        `uvm_fatal("X2P_T15_FORCE", $sformatf("Cannot force %s", path))
    end else begin
      if (!uvm_hdl_release(path))
        `uvm_fatal("X2P_T15_RELEASE", $sformatf("Cannot release %s", path))
    end
  endtask

  protected task run_injected(int port, string path, bit wr, bit mask_on,
                              int bytes, int error_word);
    x2p_t15_access_seq seq;
    bit forced, injection_good;
    int completions, waits, injected_waits;
    resp_t expected_responses[] = new[1];

    injected_waits = -1;
    seq = x2p_t15_access_seq::type_id::create("injected");
    seq.access_addr = env.scb.slave_base[port];
    seq.wr = wr;
    seq.bytes = bytes;
    if (!mask_on)
      seq.expected_resp = error_code;
    else
      seq.expected_resp = svt_axi_transaction::OKAY;

    // The pin watcher below checks the forced PSLVERR and counts wait cycles.
    // Tell the scoreboard the expected response before this request starts.
    expected_responses[0] = seq.expected_resp;
    env.scb.expect_apb_error(seq.access_addr, wr, bytes, 1, error_word,
                             -1, expected_responses);

    if (error_word == 0) begin
      drive_error(path, 1'b1);
      forced = 1'b1;
    end
    fork : check_injection
      begin
        forever begin
          @(posedge test_apb_vif.pclk);
          if (test_apb_vif.psel[port] !== 1'b1 ||
              test_apb_vif.penable !== 1'b1)
            continue;
          if (test_apb_vif.pready[port] === 1'b0) begin
            waits++;
            continue;
          end
          if (test_apb_vif.pready[port] !== 1'b1)
            continue;

          if (completions == error_word) begin
            injection_good = test_apb_vif.pslverr[port] === 1'b1 &&
                             test_apb_vif.pwrite === wr;
            injected_waits = waits;
          end else if (test_apb_vif.pslverr[port] !== 1'b0) begin
            `uvm_error("X2P_T15_WRONG_WORD",
              $sformatf("PS%0d unexpected PSLVERR on APB word %0d", port, completions))
          end
          completions++;
          waits = 0;

          // Change the forced value between APB sampling edges.
          @(negedge test_apb_vif.pclk);
          if (forced) begin
            drive_error(path, 1'b0);
            forced = 1'b0;
          end
          if (completions == error_word) begin
            drive_error(path, 1'b1);
            forced = 1'b1;
          end
        end
      end
      seq.start(env.axi_env.axi_system_env.master[0].sequencer);
    join_any
    disable check_injection;
    if (forced)
      drive_error(path, 1'b0);

    if (completions != bytes / 4 || !injection_good)
      `uvm_error("X2P_T15_INJECT_MISSING",
        $sformatf("PS%0d write=%b error_word=%0d expected APB=%0d actual=%0d seen=%b",
                  port, wr, error_word, bytes / 4, completions, injection_good))
    else begin
      `uvm_info("X2P_T15_INJECTED",
        $sformatf("PS%0d write=%b SlvErrMask=%b bytes=%0d error_word=%0d waits=%0d",
                  port, wr, mask_on, bytes, error_word, injected_waits), UVM_LOW)
      if (bytes == 4)
        saw_wait[wr][mask_on][injected_waits > 0] = 1'b1;
    end
    expected_axi++;
    expected_apb += bytes / 4;
  endtask

  protected task run_cases();
    logic [31:0] original_ir;
    string path;

    if (!uvm_config_db#(virtual apb_master_if)::get(m_env.m_agent.sqr, "", "vif", reg_vif) ||
        reg_vif == null)
      `uvm_fatal("X2P_SLVERR_CFG", "Missing APB register interface")
    wait (reg_vif.PResetn_reg === 1'b1 &&
          test_axi_vif.master_if[0].aresetn === 1'b1 &&
          test_apb_vif.presetn === 1'b1);
    for (int port = 0; port < PORT_COUNT; port++) begin
      path = $sformatf("top.apb_slave_if.pslverr[%0d]", port);
      if (!env.scb.slave_enabled[port])
        `uvm_fatal("X2P_SLVERR_CFG", $sformatf("PS%0d must be enabled", port))
      if (!uvm_hdl_check_path(path))
        `uvm_fatal("X2P_T15_PATH", $sformatf("Simulator cannot access %s", path))
    end
    access_ir(1'b0, '0, original_ir);
    if ($isunknown(original_ir[1:0]))
      `uvm_fatal("X2P_SLVERR_IR", "Cannot preserve unknown IR configuration")

    for (int port = 0; port < PORT_COUNT; port++) begin
      path = $sformatf("top.apb_slave_if.pslverr[%0d]", port);
      run_clean(port);
      // Reads precede writes whose memory effect after an APB error may differ.
      for (int dir = 0; dir < 2; dir++) begin
        for (int mask_on = 1; mask_on >= 0; mask_on--) begin
          set_mask(mask_on[0], original_ir[0]);
          repeat (2)
            run_injected(port, path, dir[0], mask_on[0], 4, 0);
        end
        if (split_enabled) begin
          // Mask is now 0 (error propagation enabled). Inject on the first and second APB word.
          run_injected(port, path, dir[0], 1'b0, 8, 0);
          run_injected(port, path, dir[0], 1'b0, 8, 1);
        end
      end
      run_clean(port);
    end
    set_mask(original_ir[1], original_ir[0]);
  endtask

  virtual task run_phase(uvm_phase phase);
    string response_name, split_policy;

    if (!uvm_config_db#(svt_axi_vif)::get(this, "env.scb", "scb_axi_vif", test_axi_vif) || test_axi_vif == null)
      `uvm_fatal("X2P_TEST_VIF", "Missing scb_axi_vif for x2p_apb_slave_err_test")
    if (!uvm_config_db#(virtual svt_apb_if)::get(this, "env.scb", "scb_apb_vif", test_apb_vif) || test_apb_vif == null)
      `uvm_fatal("X2P_TEST_VIF", "Missing scb_apb_vif for x2p_apb_slave_err_test")

    phase.raise_objection(this);
    if (!$value$plusargs("X2P_APB_ERR_RESP=%s", response_name))
      response_name = "SLVERR";
    case (response_name)
      "SLVERR": error_code = svt_axi_transaction::SLVERR;
      "DECERR": error_code = svt_axi_transaction::DECERR;
      default: `uvm_fatal("X2P_SLVERR_CFG", "Expected SLVERR or DECERR")
    endcase

    if ($value$plusargs("X2P_APB_ERR_SPLIT=%s", split_policy)) begin
      if (!(split_policy inside {"COMPLETE_AFFECTED_BEAT", "COMPLETE_ALL_BEATS"}))
        `uvm_fatal("X2P_SLVERR_CFG", "Split case requires a policy that completes both APB words")
      split_enabled = 1'b1;
    end else begin
      `uvm_warning("X2P_T15_SPLIT_NOT_RUN",
        "Split checkpoint requires a confirmed DUT policy in +X2P_APB_ERR_SPLIT")
    end
    env.scb.min_axi_transactions = 32 * 12;
    env.scb.check_memory_readback = 1'b1;
    fork
      super.run_phase(phase);
      begin
        fork : t15_timeout
          run_cases();
          begin
            #10ms;
            `uvm_fatal("X2P_SLVERR_TIMEOUT", "T15 did not complete")
          end
        join_any
        disable t15_timeout;
        phase.drop_objection(this);
      end
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    for (int dir = 0; dir < 2; dir++)
      for (int mask_on = 0; mask_on < 2; mask_on++)
        if (!saw_wait[dir][mask_on][0] || !saw_wait[dir][mask_on][1])
          `uvm_error("X2P_T15_WAIT_COVERAGE",
            $sformatf("write=%0d mask=%0d zero_wait=%b with_wait=%b",
              dir, mask_on, saw_wait[dir][mask_on][0], saw_wait[dir][mask_on][1]))
    if (env.scb.axi_completed != expected_axi || env.scb.checked_apb_count != expected_apb)
      `uvm_error("X2P_SLVERR_COUNT",
        $sformatf("Expected AXI=%0d APB=%0d, observed AXI=%0d APB=%0d",
          expected_axi, expected_apb, env.scb.axi_completed, env.scb.checked_apb_count))
  endfunction
endclass
`endif
