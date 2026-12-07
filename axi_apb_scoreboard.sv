`ifndef GUARD_X2P_UVM_SCOREBOARD
`define GUARD_X2P_UVM_SCOREBOARD

`include "x2p_functional_coverage.sv"

`uvm_analysis_imp_decl(_axi)

class axi_apb_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(axi_apb_scoreboard)

  localparam int PORTS = 32;
  typedef struct packed {
    logic [63:0] data;
    logic [7:0] strb;
    logic last;
  } write_beat_t;

  typedef struct packed {
    logic [31:0] data;
    logic error;
  } apb_read_t;

  typedef struct packed {
    logic [7:0] id;
    logic [1:0] resp;
  } axi_b_t;

  typedef struct packed {
    logic [7:0] id;
    logic [1:0] resp;
    logic last;
    logic [63:0] data;
  } axi_r_t;

  uvm_analysis_imp_axi #(svt_axi_transaction, axi_apb_scoreboard) axi_export;
  uvm_tlm_analysis_fifo #(svt_apb_transaction) apb_fifo[PORTS];
  svt_axi_vif axi_vif;
  virtual svt_apb_if apb_vif;

  bit [31:0] slave_base[PORTS];
  int unsigned window_bytes[PORTS];
  bit slave_enabled[PORTS], mask_enabled[PORTS];
  bit skip_zero_strobe_words = 0;
  int unsigned min_axi_transactions = 1;
  svt_axi_transaction::resp_type_enum decode_resp = svt_axi_transaction::SLVERR;

  // Shared handle for a pending request, its APB setup and its paired read.
  class request_state;
    bit writing, response_seen;
    logic [7:0] request_id;
    bit [31:0] request_addr;
    logic [1:0] burst;
    int port_index;
    int unsigned beats, beat_bytes, apb_word_index, read_index;
    bit write_error;
    write_beat_t write_beats[$];
    apb_read_t apb_reads[$];
    bit address_printed;
    string first_apb_port;
    string log_rows[$];
    realtime request_start_ns;
    bit [31:0] last_log_addr;
    logic [1:0] unmapped_resp, slave_error_resp;
    bit propagate_error;
    request_state prior_write;
    bit directed_error;
    int injection_index, injection_wait;
    svt_axi_transaction::resp_type_enum directed_responses[];
  endclass

  protected request_state armed_error;
  protected bit paired_port[PORTS];
  protected request_state pending[$], setup_request;
  protected write_beat_t early_w[$];
  protected bit propagate_slave_error = 1;
  protected logic [1:0] mapped_error_resp = 2'b10;
  bit require_idle_reset, require_same_addr_pair, require_overlap;
  int unsigned peak_outstanding, same_addr_pairs;

  protected bit setup_seen;
  protected logic [31:0] setup_sel, setup_addr, setup_data;
  protected logic [3:0] setup_strb;
  protected logic setup_write;
  protected int unsigned wait_cycles;
  localparam string BORDER = "+----------------+-------+------+------------+----------+--------------------+--------------------+--------+";
  int unsigned mismatch_count, axi_completed, vip_axi_completed, checked_apb_count;

  protected x2p_functional_coverage cov;

  function new(string name = "axi_apb_scoreboard", uvm_component parent = null);
    super.new(name, parent);
    cov = new();
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    begin
      // Keep the existing defaults for tests that do not set the flags.
      string selected_test;
      if ($value$plusargs("UVM_TESTNAME=%s", selected_test)) begin
        require_idle_reset = selected_test inside {"x2p_reset_idle_test", "x2p_reset_after_traffic_test"};
        require_same_addr_pair = selected_test == "x2p_same_addr_rd_wr_test";
        require_overlap = selected_test == "x2p_id_assoc_test";
      end
    end
    axi_export = new("axi_export", this);
    foreach (apb_fifo[i])
      apb_fifo[i] = new($sformatf("apb_fifo_%0d", i), this);
    if (!uvm_config_db#(svt_axi_vif)::get(this, "", "scb_axi_vif", axi_vif) ||
        axi_vif == null)
      `uvm_fatal("SCB_AXI_VIF", "Missing scb_axi_vif")
    if (!uvm_config_db#(virtual svt_apb_if)::get(this, "", "scb_apb_vif", apb_vif) ||
        apb_vif == null)
      `uvm_fatal("SCB_APB_VIF", "Missing scb_apb_vif")
    foreach (slave_base[i]) begin
      if (i < 27)
        slave_base[i] = 32'hA400_0000 + i * 32'h0010_0000;
      else
        slave_base[i] = 32'h99B0_0000 + (i - 27) * 32'h0010_0000;
      window_bytes[i] = 1024;
      slave_enabled[i] = 1;
      mask_enabled[i] = 1;
    end
  endfunction

  function void set_slave_window(int unsigned port, bit [31:0] base_addr,
                                 bit enabled = 1);
    if (port >= PORTS)
      `uvm_fatal("SCB_CFG", "Invalid APB slave index")
    slave_base[port] = base_addr;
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

  // Call after the DUT register write/readback, before issuing the tested request.
  function void set_slave_error_policy(bit enabled,
      svt_axi_transaction::resp_type_enum error_code = svt_axi_transaction::SLVERR);
    propagate_slave_error = enabled;
    mapped_error_resp = error_code;
  endfunction

  // Optional directed trial: arm before issuing its AXI command.
  function void expect_apb_error(bit [31:0] addr, bit wr, int bytes, int count,
                                 int index, int waits,
                                 svt_axi_transaction::resp_type_enum responses[]);
    if (armed_error != null || count < 1 || !(bytes inside {4,8}) ||
        index < 0 || index >= count * (bytes/4) || waits < 0 ||
        responses.size() != (wr ? 1 : count))
      `uvm_fatal("SCB_ERROR_CFG", "Invalid or overlapping error injection expectation")
    armed_error = new();
    armed_error.request_addr = addr;
    armed_error.writing = wr;
    armed_error.beats = count;
    armed_error.beat_bytes = bytes;
    armed_error.injection_index = index;
    armed_error.injection_wait = waits;
    armed_error.directed_responses = responses;
    armed_error.directed_error = 1;
  endfunction

  function void check_reset_register(bit [31:0] addr, logic [31:0] observed,
                                     bit [31:0] expected, bit [31:0] field_mask);
    if ((observed & field_mask) !== (expected & field_mask))
      fail("SCB_REG_RESET", $sformatf("addr=%h mask=%h expected=%h actual=%h",
           addr, field_mask, expected, observed));
  endfunction

  // Feed independently sampled DUT register/IRQ values after the directed event or W1C.
  function void check_decode_status_irq(bit expected_status, bit expected_irq,
                                        logic observed_status, logic observed_irq);
    if ({observed_status, observed_irq} !== {expected_status, expected_irq})
      fail("SCB_DECODE_IRQ", $sformatf("expected status/irq=%b%b actual=%b%b",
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

  protected function void check_field(request_state req, string tag, string name, bit [31:0] addr,
                                    int beat, string expected, string actual,
                                    bit passed);
    string addr_text, beat_text, row;
    addr_text = {10{" "}};
    if (!req.address_printed || addr != req.last_log_addr) begin
      addr_text = $sformatf("0x%08h", addr);
      req.last_log_addr = addr;
      req.address_printed = 1;
    end
    beat_text = beat < 0 ? "-" : $sformatf("%0d", beat);
    row = $sformatf("| %14.3f | %-5s | %4s | %-10s | %-8s | %-18s | %-18s | %-6s |",
                    $realtime / 1ns, req.writing ? "WRITE" : "READ",
                    beat_text, addr_text, name,
                    expected, actual, passed ? "PASS" : "*FAIL*");
    req.log_rows.push_back(row);
    if (!passed)
      fail(tag, $sformatf("ID=0x%02h addr=0x%08h beat=%s %s expected=%s actual=%s",
                         req.request_id, addr, beat_text, name, expected, actual));
  endfunction

  protected function string psel_label(logic [31:0] sel);
    if ($isunknown(sel))
      return "X/Z";
    if (sel == 0)
      return "NONE";
    if (!$onehot(sel))
      return "MULTI";
    return $sformatf("PS%0d", $clog2(sel));
  endfunction

  protected function string format_psel(logic [31:0] sel);
    return $sformatf("0x%08h (%s)", sel, psel_label(sel));
  endfunction

  protected function void log_request(request_state req, string state);
    string block, channel, burst_name;
    if (req == null)
      return;
    channel = req.writing ? "AW" : "AR";
    case (req.burst)
      2'b00: burst_name = "FIXED";
      2'b01: burst_name = "INCR";
      2'b10: burst_name = "WRAP";
      default: burst_name = "UNKNOWN";
    endcase
    block = $sformatf("[SCB_TXN] %s id=0x%02h addr=0x%08h APB=%s %sLEN=%0d beats=%0d %sSIZE=%0d bytes/beat=%0d %sBURST=%s(%02b) start=%0.3f ns %s",
                      req.writing ? "WRITE" : "READ", req.request_id, req.request_addr,
                      req.first_apb_port == "" ? "-" : req.first_apb_port,
                      channel, req.beats - 1, req.beats, channel, $clog2(req.beat_bytes), req.beat_bytes,
                      channel, burst_name, req.burst, req.request_start_ns, state);
    block = {block, "\n", BORDER,
             "\n|      Time (ns) | Dir   | Beat | AXI addr   | Check    | Expected           | Actual             | Status |",
             "\n", BORDER};
    foreach (req.log_rows[i]) block = {block, "\n", req.log_rows[i]};
    $display("%s", {block, "\n", BORDER});
    req.log_rows.delete();
  endfunction

  virtual function void pre_abort();
    foreach (pending[i]) log_request(pending[i], "ABORTED");
    super.pre_abort();
  endfunction

  protected function void flush_requests(string reason);
    if (require_idle_reset && (pending.size() || early_w.size() || setup_seen))
      fail("SCB_RESET_BUSY", $sformatf("%s: AXI pending=%0d W pending=%0d APB setup=%0b",
           reason, pending.size(), early_w.size(), setup_seen));
    foreach (pending[i]) log_request(pending[i], "RESET");
    armed_error = null;
    pending.delete();
    early_w.delete();
    setup_request = null;
    setup_seen = 0;
  endfunction

  function void handle_reset(string reason = "reset");
    if (reason == "T11 idle reset complete") cov.events_cg.sample(11);
    if (reason == "T12 runtime reset complete") cov.events_cg.sample(12);
    flush_requests(reason);
    wait_cycles = 0;
    foreach (apb_fifo[i])
      apb_fifo[i].flush();
    `uvm_info("SCB_RESET", reason, UVM_LOW)
  endfunction

  virtual function void write_axi(svt_axi_transaction tr);
    if (tr == null)
      fail("SCB_AXI_VIP", "AXI VIP published null");
    else
      vip_axi_completed++;
  endfunction

  protected function int decode_port(bit [31:0] addr);
    foreach (slave_base[i])
      if (slave_enabled[i] && addr >= slave_base[i] &&
          (addr-slave_base[i]) < window_bytes[i])
        return i;
    return -1;
  endfunction

  protected function int unsigned words_per_beat(request_state req);
    // AXI64 uses two APB32 words for an eight-byte beat.
    if (req.beat_bytes == 8)
      return 2;
    return 1;
  endfunction

  protected function bit [31:0] beat_addr(request_state req, int unsigned beat);
    int unsigned span, offset_in_span;
    bit [31:0] base_addr;
    case (req.burst)
      2'b00: return req.request_addr;
      2'b01: return req.request_addr + beat * req.beat_bytes;
      default: begin
        span = req.beats * req.beat_bytes;
        base_addr = req.request_addr & ~(span-1);
        offset_in_span = (req.request_addr - base_addr + beat * req.beat_bytes) % span;
        return base_addr + offset_in_span;
      end
    endcase
  endfunction

  protected function bit [31:0] word_addr(request_state req, int unsigned index);
    int unsigned beat_number, word_in_beat;
    bit [31:0] first_word_addr;

    beat_number = index / words_per_beat(req);
    word_in_beat = index % words_per_beat(req);
    first_word_addr = beat_addr(req, beat_number);
    first_word_addr[1:0] = 2'b00;
    return first_word_addr + 4 * word_in_beat;
  endfunction

  // Convert the expected AXI word address to the APB address seen on the bus.
  protected function bit [31:0] expected_paddr(int port, bit [31:0] addr);
    if (mask_enabled[port])
      return addr & (window_bytes[port] - 1);
    return addr;
  endfunction

  protected function void skip_empty_words(request_state req);
    int unsigned beat, lane;
    if (!req.writing || !skip_zero_strobe_words)
      return;
    while (req.apb_word_index < req.beats*words_per_beat(req)) begin
      beat = req.apb_word_index / words_per_beat(req);
      if (beat >= req.write_beats.size())
        return;
      lane = word_addr(req, req.apb_word_index) & 7;
      if (req.write_beats[beat].strb[lane +: 4] !== 4'b0000)
        return;
      req.apb_word_index++;
    end
  endfunction

  protected function void start_request(bit wr, logic [7:0] id,
                                        logic [31:0] addr, logic [7:0] len,
                                        logic [2:0] size, logic [1:0] kind);
    request_state req = new();
    bit reused;
    if ($isunknown({id, addr, len, size, kind}) || size > 3 || kind == 2'b11)
      `uvm_fatal("SCB_AXI_REQUEST", "Invalid AXI address or control")
    req.beat_bytes = 1 << size;
    if (addr % req.beat_bytes != 0)
      `uvm_fatal("SCB_SCOPE", "Only aligned AXI accesses are supported")
    req.beats = int'(len) + 1;
    if (kind == 2'b10 && !(req.beats inside {2, 4, 8, 16}))
      `uvm_fatal("SCB_AXI_REQUEST", "Invalid WRAP burst length")
    if (armed_error != null) begin
      if (addr !== armed_error.request_addr || wr != armed_error.writing ||
          req.beats != armed_error.beats || req.beat_bytes != armed_error.beat_bytes)
        `uvm_fatal("SCB_ERROR_CFG", "Observed command differs from the armed T15 trial")
      req.directed_error = 1;
      req.injection_index = armed_error.injection_index;
      req.injection_wait = armed_error.injection_wait;
      req.directed_responses = armed_error.directed_responses;
      armed_error = null;
    end
    req.request_id = id;
    req.request_addr = addr;
    req.port_index = decode_port(addr);
    req.burst = kind;
    req.writing = wr;
    req.unmapped_resp = decode_resp;
    req.propagate_error = propagate_slave_error;
    req.slave_error_resp = mapped_error_resp;
    foreach (pending[i])
      if (pending[i].writing == wr && pending[i].request_id === id) reused = 1;
    cov.request_cg.sample(wr, int'(kind), req.beat_bytes, req.beats, pending.size()+1, reused);
    pending.push_back(req);
    if (pending.size() > peak_outstanding)
      peak_outstanding = pending.size();
    req.request_start_ns = $realtime / 1ns;
    req.first_apb_port = "";
    req.address_printed = 0;
    `uvm_info(wr ? "SCB_AW" : "SCB_AR",
      $sformatf("addr=%08h id=%08b beats=%0d bytes=%0d expected_port=%0d",
                addr, id, req.beats, req.beat_bytes, req.port_index), UVM_HIGH)
  endfunction

  protected function void check_axi_read_data(request_state req, bit [31:0] addr,
                                           int beat, int first_word, logic [63:0] data);
    logic [7:0] expected_byte, actual_byte;
    int lane, byte_offset, word_index, byte_in_word;
    for (int k = 0; k < req.beat_bytes; k++) begin
      lane = (addr+k) & 7;
      // Locate this AXI byte in the APB words collected for this beat.
      byte_offset = addr[1:0] + k;
      word_index = first_word + byte_offset / 4;
      byte_in_word = byte_offset % 4;
      expected_byte = req.apb_reads[word_index].data[8 * byte_in_word +: 8];
      actual_byte = data[8*lane +: 8];
      check_field(req, "SCB_RDATA", "RDATA", addr, beat,
                $sformatf("b%0d=0x%02h", lane, expected_byte),
                $sformatf("b%0d=0x%02h", lane, actual_byte),
                !$isunknown({expected_byte, actual_byte}) &&
                expected_byte === actual_byte);
    end
  endfunction

  protected function logic [1:0] expected_axi_response(request_state req,
                                                        bit apb_error, int beat);
    if (req.directed_error)
      return req.directed_responses[beat];
    if (req.port_index < 0)
      return req.unmapped_resp;
    if (apb_error && req.propagate_error)
      return req.slave_error_resp;
    return 2'b00;
  endfunction

  protected function void check_write_response(request_state req,
                                               logic [7:0] id, logic [1:0] resp);
    logic [1:0] expected_resp;
    int expected_words;
    check_field(req, "SCB_BID_MISMATCH", "BID", req.request_addr, -1,
                $sformatf("%08b", req.request_id), $sformatf("%08b", id),
                id === req.request_id);

    skip_empty_words(req);
    foreach (req.write_beats[i]) begin
      bit [31:0] addr;
      logic [7:0] mask;
      addr = beat_addr(req, i);
      mask = 8'(((1 << req.beat_bytes) - 1) << addr[2:0]);
      if (!$isunknown(req.write_beats[i].strb))
        cov.strobe_cg.sample(req.beat_bytes, int'(addr[2:0]), req.write_beats[i].strb, mask);
    end
    if (req.write_beats.size() != req.beats)
      fail("SCB_W_COUNT", $sformatf("expected=%0d actual=%0d", req.beats, req.write_beats.size()));
    foreach (req.write_beats[i])
      if (req.write_beats[i].last !== (i == req.beats - 1))
        fail("SCB_WLAST", $sformatf("beat=%0d WLAST=%b", i, req.write_beats[i].last));

    expected_words = req.beats * words_per_beat(req);
    if (req.port_index >= 0 && req.apb_word_index != expected_words)
      fail("SCB_APB_WRITE_INCOMPLETE",
           $sformatf("completed words=%0d expected=%0d", req.apb_word_index, expected_words));

    expected_resp = expected_axi_response(req, req.write_error, 0);
    check_field(req, "SCB_RESP", "BRESP", req.request_addr, -1,
                $sformatf("%02b", expected_resp), $sformatf("%02b", resp),
                resp === expected_resp);
  endfunction

  protected function void check_read_response(request_state req, logic [7:0] id,
                                              logic [1:0] resp, logic last,
                                              logic [63:0] data);
    int beat, first_word, word_count;
    bit beat_error, expected_last;
    bit [31:0] addr;
    logic [1:0] expected_resp;
    beat = req.read_index;
    addr = beat_addr(req, req.read_index);
    expected_last = req.read_index == req.beats - 1;
    check_field(req, "SCB_RID_MISMATCH", "RID", addr, beat,
                $sformatf("%08b", req.request_id), $sformatf("%08b", id),
                id === req.request_id);
    check_field(req, "SCB_RLAST", "RLAST", addr, beat,
                $sformatf("%b", expected_last), $sformatf("%b", last),
                last === expected_last);

    beat_error = 0;
    if (req.port_index >= 0) begin
      word_count = words_per_beat(req);
      first_word = req.read_index * word_count;
      if (req.apb_reads.size() < first_word + word_count) begin
        fail("SCB_APB_READ_INCOMPLETE", $sformatf("RVALID before APB beat %0d completed", beat));
        return;
      end
      for (int w = 0; w < word_count; w++)
        beat_error |= (req.apb_reads[first_word + w].error === 1'b1);
      if (!beat_error)
        check_axi_read_data(req, addr, beat, first_word, data);
    end

    expected_resp = expected_axi_response(req, beat_error, beat);
    check_field(req, "SCB_RESP", "RRESP", addr, beat,
                $sformatf("%02b", expected_resp), $sformatf("%02b", resp),
                resp === expected_resp);
  endfunction

  // W data follows AW order in the lab sequences (no AXI3 W-data interleaving).
  protected function void distribute_w();
    foreach (pending[i]) begin
      if (!pending[i].writing)
        continue;
      while (early_w.size() && pending[i].write_beats.size() < pending[i].beats)
        pending[i].write_beats.push_back(early_w.pop_front());
    end
  endfunction

  protected function void accept_response(bit wr, logic [7:0] id, logic [1:0] resp,
                                          logic last, logic [63:0] data, bit ready);
    int first = -1;
    int matches_direction = 0;
    int owner = -1;
    foreach (pending[i]) begin
      if (pending[i].writing != wr)
        continue;
      matches_direction++;
      if (first < 0)
        first = i;
      if (pending[i].request_id === id) begin
        owner = i;
        break;
      end
    end
    // A single pending request lets the ID check report expected and actual ID.
    if (owner < 0 && matches_direction == 1)
      owner = first;
    if (owner >= 0) begin
      request_state req = pending[owner];
      if (!req.response_seen) begin
        if (wr)
          check_write_response(req, id, resp);
        else
          check_read_response(req, id, resp, last, data);
      end
      if (ready)
        cov.rsp_cg.sample(wr, req.port_index >= 0, resp, req.response_seen);
      req.response_seen = !ready;
      if (ready) begin
        if (!wr)
          req.read_index++;
        if (wr || req.read_index == req.beats) begin
          log_request(req, "COMPLETED");
          axi_completed++;
          pending.delete(owner);
        end
      end
      return;
    end
    fail(wr ? "SCB_B_UNEXPECTED" : "SCB_R_UNEXPECTED",
         $sformatf("No pending %s for ID=%h", wr ? "write" : "read", id));
  endfunction

  protected task monitor_axi();
    write_beat_t wb;
    request_state accepted_write;
    bit holding_b, holding_r;
    axi_b_t current_b, held_b;
    axi_r_t current_r, held_r;
    forever begin
      @(posedge axi_vif.common_aclk);
      if (axi_vif.master_if[0].aresetn !== 1'b1) begin
        flush_requests("AXI reset");
        holding_b = 0;
        holding_r = 0;
        continue;
      end

      current_b = {axi_vif.master_if[0].bid[7:0], axi_vif.master_if[0].bresp[1:0]};
      current_r = {axi_vif.master_if[0].rid[7:0], axi_vif.master_if[0].rresp[1:0],
                   axi_vif.master_if[0].rlast, axi_vif.master_if[0].rdata[63:0]};
      if (holding_b && (axi_vif.master_if[0].bvalid !== 1'b1 || current_b !== held_b))
        fail("SCB_B_STALL", $sformatf("expected=%b actual=%b", held_b, current_b));
      if (holding_r && (axi_vif.master_if[0].rvalid !== 1'b1 || current_r !== held_r))
        fail("SCB_R_STALL", $sformatf("expected=%h actual=%h", held_r, current_r));
      holding_b = axi_vif.master_if[0].bvalid === 1'b1 && axi_vif.master_if[0].bready === 1'b0;
      holding_r = axi_vif.master_if[0].rvalid === 1'b1 && axi_vif.master_if[0].rready === 1'b0;
      held_b = current_b;
      held_r = current_r;

      if (axi_vif.master_if[0].bvalid === 1'b1)
        accept_response(1, current_b.id, current_b.resp, 0, '0,
                        axi_vif.master_if[0].bready === 1'b1);
      if (axi_vif.master_if[0].rvalid === 1'b1)
        accept_response(0, current_r.id, current_r.resp, current_r.last,
                        current_r.data, axi_vif.master_if[0].rready === 1'b1);

      accepted_write = null;
      if (axi_vif.master_if[0].awvalid === 1'b1 && axi_vif.master_if[0].awready === 1'b1) begin
        start_request(1, axi_vif.master_if[0].awid[7:0], axi_vif.master_if[0].awaddr[31:0],
                         axi_vif.master_if[0].awlen, axi_vif.master_if[0].awsize[2:0],
                         axi_vif.master_if[0].awburst[1:0]);
        accepted_write = pending[$];
      end
      if (axi_vif.master_if[0].arvalid === 1'b1 && axi_vif.master_if[0].arready === 1'b1) begin
        start_request(0, axi_vif.master_if[0].arid[7:0], axi_vif.master_if[0].araddr[31:0],
                         axi_vif.master_if[0].arlen, axi_vif.master_if[0].arsize[2:0],
                         axi_vif.master_if[0].arburst[1:0]);
        if (accepted_write != null && accepted_write.request_addr == pending[$].request_addr &&
            accepted_write.port_index >= 0) begin
          pending[$].prior_write = accepted_write;
          paired_port[accepted_write.port_index] = 1;
          cov.events_cg.sample(13);
          same_addr_pairs++;
        end
      end

      if (axi_vif.master_if[0].wvalid === 1'b1 && axi_vif.master_if[0].wready === 1'b1) begin
        wb.data = axi_vif.master_if[0].wdata[63:0];
        wb.strb = axi_vif.master_if[0].wstrb[7:0];
        wb.last = axi_vif.master_if[0].wlast;
        early_w.push_back(wb);
      end
      distribute_w();
    end
  endtask

  // APB has no AXI ID. Match independent transfers by direction, port and
  // expected word address. Identical candidates use address acceptance order.
  protected function request_state find_apb_request(logic [31:0] sel);
    request_state first_unfinished_request;
    foreach (pending[i]) begin
      request_state req = pending[i];
      bit [31:0] addr;
      if (req.port_index < 0)
        continue;
      skip_empty_words(req);
      if (req.apb_word_index >= req.beats * words_per_beat(req))
        continue;
      if (first_unfinished_request == null)
        first_unfinished_request = req;
      if (req.writing !== apb_vif.pwrite)
        continue;
      addr = expected_paddr(req.port_index, word_addr(req, req.apb_word_index));
      if (sel === (32'b1 << req.port_index) && apb_vif.paddr[31:0] === addr)
        return req;
    end
    return first_unfinished_request;
  endfunction

  protected function void check_apb_setup(request_state req, logic [31:0] sel);
    bit [31:0] addr, expected_addr, expected_sel;
    int beat;
    setup_seen = 1;
    if (req != null && req.first_apb_port == "")
      req.first_apb_port = psel_label(sel);
    setup_sel = sel;
    setup_addr = apb_vif.paddr[31:0];
    setup_write = apb_vif.pwrite;
    setup_data = apb_vif.pwdata[31:0];
    setup_strb = apb_vif.pstrb[3:0];
    wait_cycles = 0;
    if (req == null || req.port_index < 0) begin
      fail("SCB_APB_EXTRA", $sformatf("Unexpected APB setup PSEL=%08h PADDR=%08h",
                                      sel, setup_addr));
      return;
    end
    if (req.prior_write != null) begin
      skip_empty_words(req.prior_write);
      if (req.prior_write.apb_word_index < req.prior_write.beats * words_per_beat(req.prior_write))
        fail("SCB_WRITE_PRIORITY", "Same-edge same-address read reached APB before write completed");
    end
    skip_empty_words(req);
    if (req.apb_word_index >= req.beats*words_per_beat(req)) begin
      fail("SCB_APB_EXTRA", "APB setup after all expected words");
      return;
    end
    addr = word_addr(req, req.apb_word_index);
    beat = req.apb_word_index / words_per_beat(req);
    if (decode_port(addr) != req.port_index)
      `uvm_fatal("SCB_SCOPE", "Burst crosses the configured APB window")
    expected_sel = 32'b1 << req.port_index;
    expected_addr = expected_paddr(req.port_index, addr);
    check_field(req, "SCB_PSEL_MISMATCH", "PSEL", addr, beat,
              format_psel(expected_sel), format_psel(sel),
              sel === expected_sel);
    check_field(req, "SCB_PADDR_MISMATCH", "PADDR", addr, beat,
              $sformatf("0x%08h", expected_addr), $sformatf("0x%08h", setup_addr),
              setup_addr === expected_addr);
    check_field(req, "SCB_PWRITE_MISMATCH", "PWRITE", addr, beat,
              $sformatf("%b", req.writing), $sformatf("%b", setup_write),
              setup_write === req.writing);
  endfunction

  protected function void check_apb_write(request_state req, bit [31:0] addr,
                                           int beat, logic [31:0] data, logic err);
    logic [31:0] expected_data;
    logic [3:0] strb;
    bit data_ok;
    int lane;

    lane = addr[2:0];
    req.write_error |= (err === 1'b1);
    if (beat >= req.write_beats.size())
      fail("SCB_W_MISSING", $sformatf("APB write before W beat=%0d", beat));
    else begin
      strb = req.write_beats[beat].strb[lane +: 4];
      expected_data = req.write_beats[beat].data[8*lane +: 32];
      data_ok = !$isunknown(strb);
      for (int k = 0; k < 4; k++) begin
        if (strb[k] !== 1'b1)
          continue;
        if ($isunknown({data[8*k +: 8], expected_data[8*k +: 8]}) ||
            data[8*k +: 8] !== expected_data[8*k +: 8])
          data_ok = 0;
      end
      check_field(req, "SCB_PSTRB", "PSTRB", addr, beat,
                $sformatf("%04b", strb), $sformatf("%04b", apb_vif.pstrb[3:0]),
                !$isunknown(strb) && apb_vif.pstrb[3:0] === strb);
      check_field(req, "SCB_WDATA", "PWDATA", addr, beat,
                $sformatf("0x%08h", expected_data), $sformatf("0x%08h", data), data_ok);
    end
  endfunction

  protected function void check_apb_completion(request_state req, int actual_port);
    bit [31:0] addr;
    logic [31:0] data;
    logic err;
    int beat;
    err = apb_vif.pslverr[actual_port];
    data = apb_vif.pwrite ? apb_vif.pwdata[31:0] : apb_vif.prdata[actual_port][31:0];
    cov.apb_cg.sample(actual_port, apb_vif.pwrite, wait_cycles);
    checked_apb_count++;
    `uvm_info("SCB_APB_DONE",
      $sformatf("PS=%0d PADDR=%08h PWRITE=%b DATA=%08h PSLVERR=%b wait=%0d",
                actual_port, apb_vif.paddr[31:0], apb_vif.pwrite,
                data, err, wait_cycles), UVM_HIGH)
    if ($isunknown(err))
      fail("SCB_PSLVERR_X", $sformatf("PS=%0d PSLVERR=%b", actual_port, err));
    if (req == null || req.port_index < 0 || req.apb_word_index >= req.beats*words_per_beat(req))
      return;

    if (req.directed_error) begin
      if (err !== (req.apb_word_index == req.injection_index))
        fail("SCB_ERROR_INJECTION", $sformatf("PS%0d word=%0d expected error at %0d PSLVERR=%b",
             actual_port, req.apb_word_index, req.injection_index, err));
      if (req.apb_word_index == req.injection_index && wait_cycles != req.injection_wait)
        fail("SCB_INJECT_WAIT", $sformatf("expected waits=%0d observed=%0d",
             req.injection_wait, wait_cycles));
    end
    if (req.directed_error && err === 1'b1)
      cov.error_cg.sample(req.writing, req.propagate_error, wait_cycles > 0,
                      req.beat_bytes == 8, (req.apb_word_index % 2) == 1);
    if (!req.writing && req.beat_bytes == 8 &&
        (req.apb_word_index % 2) == 1 && wait_cycles > 0)
      cov.events_cg.sample(3);
    addr = word_addr(req, req.apb_word_index);
    beat = req.apb_word_index / words_per_beat(req);
    if (actual_port == req.port_index &&
        apb_vif.paddr[31:0] === expected_paddr(actual_port, addr)) begin
      if (addr == slave_base[actual_port])
        cov.route_cg.sample(actual_port, req.writing, 0);
      else if (addr == slave_base[actual_port] + window_bytes[actual_port]/2)
        cov.route_cg.sample(actual_port, req.writing, 1);
      else if (addr == slave_base[actual_port] + window_bytes[actual_port]-4)
        cov.route_cg.sample(actual_port, req.writing, 2);
    end
    if (req.writing)
      check_apb_write(req, addr, beat, data, err);
    else
      req.apb_reads.push_back('{data: data, error: err});
    req.apb_word_index++;
  endfunction

  protected task monitor_apb();
    logic [31:0] sel;
    int actual_port;
    forever begin
      @(posedge apb_vif.pclk);
      if (apb_vif.presetn !== 1'b1) begin
        if (require_idle_reset) flush_requests("APB reset");
        setup_seen = 0;
        wait_cycles = 0;
        continue;
      end
      for (int i = 0; i < PORTS; i++)
        sel[i] = apb_vif.psel[i];
      if ($isunknown(sel))
        fail("SCB_PSEL_X", $sformatf("PSEL=%032b", sel));
      if (sel === '0) begin
        if (setup_seen || apb_vif.penable === 1'b1)
          fail("SCB_APB_NO_SEL", "PSEL dropped or PENABLE asserted without PSEL");
        setup_seen = 0;
        continue;
      end
      if (apb_vif.penable === 1'b0) begin
        if (setup_seen)
          fail("SCB_APB_SETUP_REPEAT", "Setup before prior transfer completed");
        setup_request = find_apb_request(sel);
        check_apb_setup(setup_request, sel);
        continue;
      end
      if (apb_vif.penable !== 1'b1 || !setup_seen) begin
        fail("SCB_APB_PHASE", "Access without a valid sampled setup");
        continue;
      end
      if (sel !== setup_sel || apb_vif.paddr[31:0] !== setup_addr ||
          apb_vif.pwrite !== setup_write ||
          (setup_write === 1'b1 && (apb_vif.pstrb[3:0] !== setup_strb ||
                                    apb_vif.pwdata[31:0] !== setup_data))) begin
        fail("SCB_APB_STABILITY", "APB signals changed before transfer completed");
      end
      if ($isunknown(sel) || !$onehot(sel))
        continue;
      actual_port = $clog2(sel); // sel is known and one-hot here.
      if (apb_vif.pready[actual_port] === 1'b1) begin
        check_apb_completion(setup_request, actual_port);
        setup_request = null;
        setup_seen = 0;
        wait_cycles = 0;
      end
      else begin
        wait_cycles++;
        if ($isunknown(apb_vif.pready[actual_port]))
          fail("SCB_PREADY_X", $sformatf("PS=%0d", actual_port));
        if (wait_cycles == 1 || wait_cycles == 32)
          `uvm_info("SCB_APB_WAIT", $sformatf("PS=%0d PADDR=%08h cycles=%0d",
                    actual_port, setup_addr, wait_cycles), UVM_HIGH)
      end
    end
  endtask

  protected task drain_fifo(int port);
    svt_apb_transaction tr;
    forever begin
      apb_fifo[port].get(tr);
      if (tr == null)
        fail("SCB_APB_VIP_NULL", $sformatf("PS=%0d", port));
    end
  endtask

  virtual task run_phase(uvm_phase phase);
    foreach (apb_fifo[i]) begin
      automatic int port = i;
      fork
        drain_fifo(port);
      join_none
    end
    fork
      monitor_axi();
      monitor_apb();
    join
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    foreach (pending[i]) begin
      log_request(pending[i], "PENDING");
      fail("SCB_AXI_PENDING", $sformatf("addr=%08h id=%02h",
           pending[i].request_addr, pending[i].request_id));
    end
    if (early_w.size()) fail("SCB_W_PENDING", $sformatf("unmatched W beats=%0d", early_w.size()));
    if (require_overlap && peak_outstanding < 2)
      fail("SCB_NO_OVERLAP", "No overlapping AXI requests observed");
    if (armed_error != null)
      fail("SCB_ERROR_MISSING", "Armed error trial never received an AXI request");
    if (require_same_addr_pair)
      foreach (paired_port[i])
        if (slave_enabled[i] && !paired_port[i])
          fail("SCB_NO_SIMULTANEOUS_RW", $sformatf("PS%0d missing same-edge AW/AR", i));
    if (setup_seen)
      fail("SCB_APB_PENDING", $sformatf("PSEL=%08h PADDR=%08h wait=%0d",
                                       setup_sel, setup_addr, wait_cycles));
    if (axi_completed < min_axi_transactions)
      fail("SCB_TRAFFIC", $sformatf("expected_at_least=%0d completed=%0d",
                                   min_axi_transactions, axi_completed));
    `uvm_info("SCB_COVERAGE",
      $sformatf("REQ=%0.1f APB=%0.1f ROUTE=%0.1f STRB=%0.1f RSP=%0.1f ERR=%0.1f EVENTS=%0.1f",
        cov.request_cg.get_inst_coverage(), cov.apb_cg.get_inst_coverage(),
        cov.route_cg.get_inst_coverage(), cov.strobe_cg.get_inst_coverage(),
        cov.rsp_cg.get_inst_coverage(), cov.error_cg.get_inst_coverage(),
        cov.events_cg.get_inst_coverage()), UVM_LOW)
    `uvm_info("SCB_SUMMARY", $sformatf("AXI_bus=%0d AXI_VIP=%0d APB=%0d mismatches=%0d",
               axi_completed, vip_axi_completed, checked_apb_count, mismatch_count), UVM_LOW)
  endfunction
endclass

`endif
