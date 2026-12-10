`ifndef GUARD_X2P_UVM_SCOREBOARD
`define GUARD_X2P_UVM_SCOREBOARD

`include "uvm_macros.svh"

class axi_apb_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(axi_apb_scoreboard)

  localparam int    PORTS  = 32;
  // Directed APB error-injection expectation (armed before a single AXI request)
  typedef struct {
    bit                                 armed;
    bit [31:0]                          addr;
    bit                                 is_write;
    int unsigned                        beats;
    int unsigned                        beat_bytes;
    int                                 inject_idx;
    int                                 inject_wait;
    svt_axi_transaction::resp_type_enum exp_resps[];
  } err_inj_t;

  typedef struct {
    logic [31:0] addr, data;
    logic [3:0] strb;
    logic error_seen;
    int waits;
    realtime observed_ns;
  } apb_word;
  // Per-slave, per-direction streams. A monitor may publish APB before AXI.
  protected apb_word words[PORTS][2][$];
  protected err_inj_t err_inj;
  protected bit propagate_slave_error = 1;
  protected logic [1:0] mapped_error_resp = 2'b10;
  int unsigned mismatch_count, axi_completed, vip_axi_completed, checked_apb_count;
  int unsigned omitted_zero_strobe_words;
  bit allow_optional_zero_strobe_words;
  uvm_analysis_imp #(svt_axi_transaction, axi_apb_scoreboard) axi_export;
  uvm_tlm_analysis_fifo #(svt_apb_transaction) apb_fifo[PORTS];
  // ID-only observation. Functional data still comes from the VIP items.
  localparam int AXI_ID_WIDTH = 8;
  typedef logic [AXI_ID_WIDTH-1:0] axi_id_t;
  protected svt_axi_vif id_vif;
  protected int unsigned pending_ids[2][1 << AXI_ID_WIDTH];

  // Address map and policy settings
  bit [31:0]   slave_base[PORTS];
  int unsigned window_bytes[PORTS];
  bit          slave_enabled[PORTS];
  bit          mask_enabled[PORTS];
  // Retained for tests written against the earlier scoreboard API.
  bit          check_memory_readback  = 0;
  bit          skip_zero_strobe_words = 0;
  int unsigned min_axi_transactions   = 1;
  svt_axi_transaction::resp_type_enum decode_resp = svt_axi_transaction::SLVERR;

  // Optional check flags (configured via uvm_config_db or directly by test/env)
  bit          require_idle_reset     = 0;
  bit          require_same_addr_pair = 0;
  bit          require_overlap        = 0;
  function new(string name = "axi_apb_scoreboard", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    // Optional test-level check flags (avoids hardcoding testcase names)
    void'(uvm_config_db#(bit)::get(this, "", "require_idle_reset",     require_idle_reset));
    void'(uvm_config_db#(bit)::get(this, "", "require_same_addr_pair", require_same_addr_pair));
    void'(uvm_config_db#(bit)::get(this, "", "require_overlap",        require_overlap));

    if (!uvm_config_db#(svt_axi_vif)::get(this, "", "scb_axi_vif", id_vif) ||
        id_vif == null)
      `uvm_fatal("SCB_ID_VIF", "AXI ID checking requires scb_axi_vif")

    axi_export = new("axi_export", this);
    foreach (apb_fifo[i])
      apb_fifo[i] = new($sformatf("apb_fifo_%0d", i), this);

    foreach (slave_base[i]) begin
      if (i < 27)
        slave_base[i] = 32'hA400_0000 + i * 32'h0010_0000;
      else
        slave_base[i] = 32'h99B0_0000 + (i - 27) * 32'h0010_0000;
      window_bytes[i]  = 1024;
      slave_enabled[i] = 1;
      mask_enabled[i]  = 1;
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Configuration setters (existing signatures preserved for test compatibility)
  // ---------------------------------------------------------------------------
  function void set_slave_window(int unsigned port, bit [31:0] base_addr, bit enabled = 1);
    if (port >= PORTS)
      `uvm_fatal("SCB_CFG", "Invalid APB slave index")
    slave_base[port]    = base_addr;
    slave_enabled[port] = enabled;
  endfunction

  function void set_window_bytes(int unsigned port, int unsigned bytes);
    if (port >= PORTS || !(bytes inside {1024, 2048, 4096, 8192, 16384, 32768, 65536, 131072, 262144}))
      `uvm_fatal("SCB_CFG", "Invalid APB slave index or window size")
    window_bytes[port] = bytes;
  endfunction

  function void set_addr_mask(int unsigned port, bit enabled);
    if (port >= PORTS)
      `uvm_fatal("SCB_CFG", "Invalid APB slave index")
    mask_enabled[port] = enabled;
  endfunction

  function void set_decode_response(svt_axi_transaction::resp_type_enum response);
    decode_resp = response;
  endfunction

  function void set_zero_strobe_policy(bit skip_transfer);
    skip_zero_strobe_words = skip_transfer;
  endfunction

  function void set_slave_error_policy(
    bit enabled,
    svt_axi_transaction::resp_type_enum error_code = svt_axi_transaction::SLVERR
  );
    propagate_slave_error = enabled;
    mapped_error_resp     = error_code;
  endfunction

  // waits = -1 supplies the expected AXI response only.
  function void expect_apb_error(
    bit [31:0] addr,
    bit wr,
    int bytes,
    int count,
    int index,
    int waits,
    svt_axi_transaction::resp_type_enum responses[]
  );
    if (err_inj.armed || count < 1 || !(bytes inside {4, 8}) ||
        index < 0 || index >= count * (bytes / 4) || waits < -1 ||
        responses.size() != (wr ? 1 : count))
      `uvm_fatal("SCB_ERROR_CFG", "Invalid or overlapping error injection expectation")

    err_inj.armed       = 1;
    err_inj.addr        = addr;
    err_inj.is_write    = wr;
    err_inj.beats       = count;
    err_inj.beat_bytes  = bytes;
    err_inj.inject_idx  = index;
    err_inj.inject_wait = waits;
    err_inj.exp_resps   = responses;
  endfunction

  // ---------------------------------------------------------------------------
  // Register, IRQ, FIFO and reset checkers
  // ---------------------------------------------------------------------------
  function void check_reset_register(
    bit [31:0] addr,
    logic [31:0] observed,
    bit [31:0] expected,
    bit [31:0] field_mask
  );
    if ((observed & field_mask) !== (expected & field_mask))
      fail("SCB_REG_RESET",
        $sformatf("addr=%h mask=%h expected=%h actual=%h",
                  addr, field_mask, expected, observed));
  endfunction

  function void check_decode_status_irq(
    bit expected_status,
    bit expected_irq,
    logic observed_status,
    logic observed_irq
  );
    if ({observed_status, observed_irq} !== {expected_status, expected_irq})
      fail("SCB_DECODE_IRQ",
        $sformatf("expected status/irq=%b%b actual=%b%b",
                  expected_status, expected_irq, observed_status, observed_irq));
  endfunction

  function void check_fifo_empty(logic observed_empty);
    if (observed_empty !== 1'b1)
      fail("SCB_FIFO_EMPTY", $sformatf("empty after reset=%b", observed_empty));
  endfunction

  protected function void fail(string tag, string message);
    mismatch_count++;
    `uvm_error(tag, message)
  endfunction

  protected function int decode_port(bit [31:0] addr);
    foreach (slave_base[i]) begin
      if (slave_enabled[i] && addr >= slave_base[i] &&
          (addr - slave_base[i]) < window_bytes[i])
        return i;
    end
    return -1;
  endfunction

  typedef struct {
    int port;
    logic [31:0] addr, data;
    logic [3:0] lanes;
    int beat;
    bit [31:0] axi_addr;
    int index_in_burst;
    bit optional_zero;
  } expected_word;

  class completed_request;
    bit wr, propagate, injected;
    logic [1:0] error_response;
    expected_word expected[$];
    logic [1:0] responses[$];
    err_inj_t trial;
    logic [7:0] id;
    bit [31:0] addr;
    int beats;
    realtime observed_ns;
    string burst;
    int beat_bytes;
    string apb_port;
    string log_rows[$];
    bit address_printed;
    bit [31:0] last_log_addr;
  endclass
  protected completed_request requests[$];

  localparam string BORDER = "+----------------+-------+------+------------+----------+--------------------+--------------------+--------+";

  protected function void print_transaction(completed_request req);
    string channel, block;
    logic [1:0] burst_code;
    channel = req.wr ? "AW" : "AR";
    case (req.burst)
      "FIXED": burst_code = 2'b00;
      "INCR":  burst_code = 2'b01;
      "WRAP":  burst_code = 2'b10;
      default: burst_code = 2'bxx;
    endcase
    block = $sformatf("[SCB_TXN] %s id=0x%02h addr=0x%08h APB=%s %sLEN=%0d beats=%0d %sSIZE=%0d bytes/beat=%0d %sBURST=%s(%02b) COMPLETED",
      req.wr ? "WRITE" : "READ", req.id, req.addr, req.apb_port == "" ? "-" : req.apb_port,
      channel, req.beats - 1, req.beats, channel, $clog2(req.beat_bytes), req.beat_bytes,
      channel, req.burst, burst_code);
    block = {block, "\n", BORDER,
      "\n|      Time (ns) | Dir   | Beat | AXI addr   | Check    | Expected           | Actual             | Status |",
      "\n", BORDER};
    foreach (req.log_rows[i])
      block = {block, "\n", req.log_rows[i]};
    $display("%s", {block, "\n", BORDER});
    req.log_rows.delete();
  endfunction

  protected function void log_row(completed_request req, realtime observed_ns,
      int beat, bit [31:0] axi_addr, string tag, string field,
      string expected, string actual, bit passed);
    string beat_label = beat < 0 ? "-" : $sformatf("%0d", beat);
    string addr_text = "          ";
    if (!req.address_printed || req.last_log_addr != axi_addr) begin
      addr_text = $sformatf("0x%08h", axi_addr);
      req.address_printed = 1;
      req.last_log_addr = axi_addr;
    end
    req.log_rows.push_back($sformatf("| %14.3f | %-5s | %4s | %-10s | %-8s | %-18s | %-18s | %-6s |",
      observed_ns, req.wr ? "WRITE" : "READ", beat_label, addr_text, field, expected, actual,
      passed ? "PASS" : "*FAIL*"));
    if (!passed)
      fail(tag, $sformatf("%s AXI=%08h ID=%02h beat=%s expected=%s actual=%s",
                         field, axi_addr, req.id, beat_label, expected, actual));
  endfunction

  // Consume completed APB monitor items in FIFO order for each physical port.
  protected function void observe_apb(int port, svt_apb_transaction tr);
    apb_word w;
    bit wr;
    if (tr == null) begin
      fail("SCB_APB_NULL", "Null APB monitor item");
      return;
    end
    wr = tr.xact_type == svt_apb_transaction::WRITE;
    w.observed_ns = $realtime / 1ns;
    w.addr = tr.address;
    w.data = tr.data;
    w.strb = tr.pstrb;
    w.error_seen = tr.pslverr_enable;
    w.waits = tr.num_wait_cycles;
    checked_apb_count++;
    words[port][wr].push_back(w);
  endfunction

  protected function void collect_apb();
    svt_apb_transaction tr;
    foreach (apb_fifo[p])
      while (apb_fifo[p].try_get(tr)) observe_apb(p, tr);
  endfunction

  protected function void check_response_id(bit wr, axi_id_t actual_id, bit last);
    string expected_ids;
    if (!$isunknown(actual_id) && pending_ids[wr][actual_id] != 0) begin
      if (last)
        pending_ids[wr][actual_id]--;
      return;
    end

    expected_ids = "";
    for (int id = 0; id < (1 << AXI_ID_WIDTH); id++) begin
      if (pending_ids[wr][id] != 0)
        expected_ids = {expected_ids,
                        $sformatf(" %b", AXI_ID_WIDTH'(id))};
    end
    if (expected_ids == "")
      expected_ids = " <none>";
    fail(wr ? "SCB_BID_MISMATCH" : "SCB_RID_MISMATCH",
         $sformatf("%s expected outstanding ID(s)=%s actual=%b",
                   wr ? "BID" : "RID", expected_ids, actual_id));
  endfunction

  protected task monitor_axi_ids();
    axi_id_t request_id;
    forever begin
      @(posedge id_vif.common_aclk or negedge id_vif.master_if[0].aresetn);
      if (id_vif.master_if[0].aresetn !== 1'b1) begin
        foreach (pending_ids[wr, id])
          pending_ids[wr][id] = 0;
        continue;
      end

      // Responses can only refer to requests accepted on an earlier edge.
      if ({id_vif.master_if[0].bvalid, id_vif.master_if[0].bready} === 2'b11)
        check_response_id(1, id_vif.master_if[0].bid[AXI_ID_WIDTH-1:0], 1);
      if ({id_vif.master_if[0].rvalid, id_vif.master_if[0].rready} === 2'b11)
        check_response_id(0, id_vif.master_if[0].rid[AXI_ID_WIDTH-1:0],
                          id_vif.master_if[0].rlast === 1'b1);

      if ({id_vif.master_if[0].awvalid, id_vif.master_if[0].awready} === 2'b11) begin
        request_id = id_vif.master_if[0].awid[AXI_ID_WIDTH-1:0];
        if (!$isunknown(request_id))
          pending_ids[1][request_id]++;
      end
      if ({id_vif.master_if[0].arvalid, id_vif.master_if[0].arready} === 2'b11) begin
        request_id = id_vif.master_if[0].arid[AXI_ID_WIDTH-1:0];
        if (!$isunknown(request_id))
          pending_ids[0][request_id]++;
      end
    end
  endtask

  virtual task run_phase(uvm_phase phase);
    fork
      monitor_axi_ids();
    join_none
    foreach (apb_fifo[p]) begin
      automatic int port = p;
      fork
        begin
          svt_apb_transaction tr;
          forever begin
            apb_fifo[port].get(tr);
            observe_apb(port, tr);
          end
        end
      join_none
    end
    wait fork;
  endtask

  virtual function void write(svt_axi_transaction tr);
    completed_request req = new;
    int bytes, span, port;
    bit [31:0] first, base, addr, word_addr;
    if (tr == null) begin
      fail("SCB_AXI_NULL", "Null AXI monitor item");
      return;
    end
    collect_apb();
    axi_completed++;
    vip_axi_completed++;
    req.wr = tr.xact_type == svt_axi_transaction::WRITE;
    req.observed_ns = $realtime / 1ns;
    req.burst = tr.burst_type.name();
    req.id = tr.id;
    req.addr = tr.addr;
    req.beats = tr.burst_length;
    case (tr.burst_size)
      svt_axi_transaction::BURST_SIZE_8BIT:  bytes = 1;
      svt_axi_transaction::BURST_SIZE_16BIT: bytes = 2;
      svt_axi_transaction::BURST_SIZE_32BIT: bytes = 4;
      svt_axi_transaction::BURST_SIZE_64BIT: bytes = 8;
      default: begin fail("SCB_SIZE", "Unsupported AXI size"); return; end
    endcase
    req.beat_bytes = bytes;
    if (req.beats <= 0 || (!req.wr && tr.rresp.size() != req.beats)) begin
      fail("SCB_LENGTH", $sformatf("addr=%h beats=%0d", req.addr, req.beats));
      return;
    end
    if (req.wr) req.responses.push_back(tr.bresp);
    else foreach (tr.rresp[b]) req.responses.push_back(tr.rresp[b]);
    if (decode_port(req.addr) < 0) begin
      foreach (req.responses[b])
        log_row(req, req.observed_ns, req.wr ? -1 : b, req.addr, "SCB_DECODE_RESP",
          req.wr ? "BRESP" : "RRESP", $sformatf("%02b", decode_resp),
          $sformatf("%02b", req.responses[b]), req.responses[b] === decode_resp);
      print_transaction(req);
      return;
    end
    if (tr.data.size() != req.beats || (req.wr && tr.wstrb.size() != req.beats)) begin
      fail("SCB_LENGTH", "Incomplete AXI monitor data or strobe array");
      return;
    end
    req.propagate = propagate_slave_error;
    req.error_response = mapped_error_resp;
    if (err_inj.armed && err_inj.addr == req.addr && err_inj.is_write == req.wr) begin
      req.injected = 1;
      req.trial = err_inj;
      if (req.beats != err_inj.beats || bytes != err_inj.beat_bytes)
        fail("SCB_INJECTION", "AXI burst differs from armed error trial");
      err_inj.armed = 0;
    end
    first = req.addr;
    span = bytes * req.beats;
    base = first - first % span;
    for (int b = 0; b < req.beats; b++) begin
      case (tr.burst_type)
        svt_axi_transaction::FIXED: addr = first;
        svt_axi_transaction::INCR: addr = b == 0 ? first : (first & ~(bytes-1)) + b*bytes;
        svt_axi_transaction::WRAP: addr = base + ((first-base+b*bytes) % span);
        default: begin fail("SCB_BURST", "Unknown AXI burst type"); return; end
      endcase
      for (word_addr = addr & ~32'd3; ; word_addr += 4) begin
        expected_word w;
        bit [31:0] beat_base = addr & ~(bytes-1);
        port = decode_port(word_addr);
        if (port < 0) begin fail("SCB_WINDOW", "Burst leaves mapped window"); return; end
        w.port = port;
        w.addr = mask_enabled[port] ? word_addr & (window_bytes[port]-1) : word_addr;
        // Narrow VIP items store data and strobes relative to the beat.
        // Place each byte into its APB word lane using the byte address.
        w.data = '0;
        w.lanes = '0;
        for (int k = 0; k < 4; k++) begin
          if (word_addr+k >= addr && word_addr+k-beat_base < bytes) begin
            int vip_byte = int'(word_addr+k-beat_base);
            w.data[8*k +: 8] = tr.data[b][8*vip_byte +: 8];
            w.lanes[k] = req.wr ? tr.wstrb[b][vip_byte] : 1'b1;
          end
        end
        w.axi_addr = addr;
        w.beat = b;
        w.index_in_burst = b*((bytes+3)/4) + ((word_addr-(addr & ~32'd3))/4);
        w.optional_zero = req.wr && w.lanes === 0 && allow_optional_zero_strobe_words;
        if (!(req.wr && w.lanes === 0 && skip_zero_strobe_words))
          req.expected.push_back(w);
        if (word_addr[31:2] == (((addr & ~(bytes-1)) | (bytes-1)) >> 2)) break;
      end
    end
    requests.push_back(req);
  endfunction

  // Completed requests with independent IDs may be published in different order.
  // Match by physical port, direction and local address, preserving beat order.
  protected function void compare_request(completed_request req);
    bit errors[] = new[req.beats];
    int cursor[PORTS];
    logic [1:0] expected_resp;
    foreach (req.expected[i]) begin
      expected_word e = req.expected[i];
      int p = e.port;
      int match_idx = -1;
      apb_word actual;
      for (int j = cursor[p]; j < words[p][req.wr].size(); j++)
        if (words[p][req.wr][j].addr === e.addr &&
            (!e.optional_zero || words[p][req.wr][j].strb === 0)) begin
          match_idx = j;
          break;
        end
      if (match_idx < 0) begin
        if (e.optional_zero) omitted_zero_strobe_words++;
        else log_row(req, req.observed_ns, e.beat, e.axi_addr, "SCB_APB_MISSING", "APB word",
          $sformatf("PS%0d @%08h", p, e.addr), "missing", 0);
        continue;
      end
      actual = words[p][req.wr][match_idx];
      words[p][req.wr].delete(match_idx);
      cursor[p] = match_idx;
      // PSEL is represented by the APB monitor's port index.
      if (req.apb_port == "")
        req.apb_port = $sformatf("PS%0d", p);
      log_row(req, actual.observed_ns, e.beat, e.axi_addr, "SCB_APB_ROUTE", "PSEL",
        $sformatf("0x%08h (PS%0d)", 32'b1 << e.port, e.port),
        $sformatf("0x%08h (PS%0d)", 32'b1 << p, p), p == e.port);
      log_row(req, actual.observed_ns, e.beat, e.axi_addr, "SCB_APB_ROUTE", "PADDR",
        $sformatf("0x%08h", e.addr), $sformatf("0x%08h", actual.addr), actual.addr === e.addr);
      if ($isunknown(actual.error_seen)) fail("SCB_PSLVERR", "Unknown APB error status");
      errors[e.beat] |= actual.error_seen === 1'b1;
      if (req.injected && req.trial.inject_wait >= 0) begin
        bit want_error = e.index_in_burst == req.trial.inject_idx;
        log_row(req, actual.observed_ns, e.beat, e.axi_addr, "SCB_INJECTION", "PSLVERR",
          $sformatf("%b", want_error), $sformatf("%b", actual.error_seen), actual.error_seen === want_error);
        if (want_error)
          log_row(req, actual.observed_ns, e.beat, e.axi_addr, "SCB_INJECTION", "WAIT",
            $sformatf("%0d", req.trial.inject_wait), $sformatf("%0d", actual.waits),
            actual.waits == req.trial.inject_wait);
      end
      if (req.wr) begin
        bit [31:0] data_mask = '0;
        logic [31:0] expected_data, actual_data;
        log_row(req, actual.observed_ns, e.beat, e.axi_addr, "SCB_PSTRB", "PSTRB",
          $sformatf("%04b", e.lanes), $sformatf("%04b", actual.strb),
          !$isunknown(e.lanes) && actual.strb === e.lanes);
        for (int k = 0; k < 4; k++)
          if (e.lanes[k] === 1'b1)
            data_mask[8*k +: 8] = 8'hff;
        if (data_mask != 0) begin
          expected_data = e.data & data_mask;
          actual_data = actual.data & data_mask;
          log_row(req, actual.observed_ns, e.beat, e.axi_addr, "SCB_DATA", "PWDATA",
            $sformatf("0x%08h", e.data), $sformatf("0x%08h", actual.data),
            !$isunknown(expected_data) && actual_data === expected_data);
        end
      end else if (req.responses[e.beat] === 0 && !actual.error_seen) begin
        for (int k = 0; k < 4; k++)
          if (e.lanes[k]) begin
            logic [7:0] axi_byte = e.data[8*k +: 8];
            logic [7:0] apb_byte = actual.data[8*k +: 8];
            log_row(req, req.observed_ns, e.beat, e.axi_addr, "SCB_DATA", "RDATA",
              $sformatf("b%0d=0x%02h", k, apb_byte), $sformatf("b%0d=0x%02h", k, axi_byte),
              !$isunknown(axi_byte) && apb_byte === axi_byte);
          end
      end
    end
    foreach (req.responses[b]) begin
      expected_resp = req.propagate && (req.wr ? errors.or() : errors[b]) ? req.error_response : 2'b00;
      if (req.injected && b < req.trial.exp_resps.size()) expected_resp = req.trial.exp_resps[b];
      log_row(req, req.observed_ns, req.wr ? -1 : b, req.addr, "SCB_AXI_RESP",
        req.wr ? "BRESP" : "RRESP", $sformatf("%02b", expected_resp),
        $sformatf("%02b", req.responses[b]), req.responses[b] === expected_resp);
    end
    print_transaction(req);
  endfunction

  protected function void reconcile();
    collect_apb();
    foreach (requests[i]) compare_request(requests[i]);
    requests.delete();
    foreach (words[p,d]) begin
      if (words[p][d].size())
        fail("SCB_APB_EXTRA", $sformatf("PS%0d write=%0d first unexpected PADDR=%h count=%0d", p, d, words[p][d][0].addr, words[p][d].size()));
      words[p][d].delete();
    end
  endfunction

  function void handle_reset(string reason = "reset", bit clear_memory = 1);
    reconcile();
    err_inj.armed = 0;
    `uvm_info("SCB_RESET", reason, UVM_LOW)
  endfunction

  virtual function void extract_phase(uvm_phase phase);
    super.extract_phase(phase);
    reconcile();
  endfunction

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    if (err_inj.armed) fail("SCB_INJECTION", "Missing AXI error trial");
    if (axi_completed < min_axi_transactions) fail("SCB_TRAFFIC", "Too few completed AXI transactions");
    if (require_overlap || require_same_addr_pair)
      fail("SCB_TIMING", "Requested handshake timing check requires a VIP timing checker");
    `uvm_info("SCB_SUMMARY", $sformatf("AXI_VIP=%0d APB_VIP=%0d mismatches=%0d", axi_completed, checked_apb_count, mismatch_count), UVM_LOW)
  endfunction
endclass
`endif
