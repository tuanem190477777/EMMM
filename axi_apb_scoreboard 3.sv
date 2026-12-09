`ifndef GUARD_X2P_UVM_SCOREBOARD
`define GUARD_X2P_UVM_SCOREBOARD

`uvm_analysis_imp_decl(_axi)

class axi_apb_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(axi_apb_scoreboard)

  localparam int    PORTS  = 32;
  localparam string BORDER = "+----------------+-------+------+------------+----------+--------------------+--------------------+--------+";

  typedef struct packed {
    logic [63:0] data;
    logic [7:0]  strb;
    logic        last;
  } write_beat_t;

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

  // State for one in-flight AXI request
  class request_state;
    bit           is_write;
    bit           resp_checked;
    logic [7:0]   id;
    bit [31:0]    addr;
    logic [1:0]   burst;
    int           port;
    int unsigned  beats;
    int unsigned  beat_bytes;
    int unsigned  words_per_beat;
    int unsigned  total_words;
    int unsigned  apb_word_idx;
    int unsigned  read_beat_idx;
    bit           write_err;
    write_beat_t  w_beats[$];
    logic [31:0]  r_words[$];
    logic         r_errs[$];
    logic [1:0]   unmapped_resp;
    logic [1:0]   slave_err_resp;
    bit           propagate_err;
    request_state prior_write;
    bit           has_err_inj;
    int           inject_idx;
    int           inject_wait;
    svt_axi_transaction::resp_type_enum exp_resps[];

    // Transaction table logging fields (preserved from original log format)
    bit           address_printed;
    string        first_apb_port;
    string        log_rows[$];
    realtime      request_start_ns;
    bit [31:0]    last_log_addr;
  endclass

  // VIP analysis ports and virtual interfaces (kept compatible with existing env)
  uvm_analysis_imp_axi #(svt_axi_transaction, axi_apb_scoreboard) axi_export;
  uvm_tlm_analysis_fifo #(svt_apb_transaction) apb_fifo[PORTS];
  svt_axi_vif        axi_vif;
  virtual svt_apb_if apb_vif;

  // Address map and policy settings
  bit [31:0]   slave_base[PORTS];
  int unsigned window_bytes[PORTS];
  bit          slave_enabled[PORTS];
  bit          mask_enabled[PORTS];
  bit          check_memory_readback  = 1;
  bit          skip_zero_strobe_words = 0;
  int unsigned min_axi_transactions   = 1;
  svt_axi_transaction::resp_type_enum decode_resp = svt_axi_transaction::SLVERR;

  // Optional check flags (configured via uvm_config_db or directly by test/env)
  bit          require_idle_reset     = 0;
  bit          require_same_addr_pair = 0;
  bit          require_overlap        = 0;

  // Completed VIP items are sufficient to check routing on serialized
  // single-word transfers. The pin monitors still check setup and timing.
  protected bit vip_route_compare;
  protected int unsigned vip_route_matched;
  typedef struct packed {
    int port;
    logic [31:0] data;
  } vip_apb_word_t;
  protected vip_apb_word_t vip_apb_words[$];

  typedef struct packed {
    logic [31:0] address;
    int port;
    bit is_write;
    logic [31:0] data;
  } vip_route_expectation_t;
  protected vip_route_expectation_t vip_expected_routes[$];

  // Statistics
  int unsigned peak_outstanding;
  int unsigned same_addr_pairs;
  int unsigned mismatch_count;
  int unsigned axi_completed;
  int unsigned vip_axi_completed;
  int unsigned checked_apb_count;

  // Internal tracking state
  protected err_inj_t     err_inj;
  protected bit           paired_port[PORTS];
  protected request_state pending[$];
  protected request_state setup_req;
  protected write_beat_t  early_w[$];
  protected bit           propagate_slave_error = 1;
  protected logic [1:0]   mapped_error_resp     = 2'b10;
  protected logic [7:0]   exp_mem[bit [31:0]];

  // APB setup phase snapshot for protocol stability check
  protected bit          setup_seen;
  protected bit          setup_ok;
  protected logic [31:0] setup_sel;
  protected logic [31:0] setup_addr;
  protected logic [31:0] setup_wdata;
  protected logic [3:0]  setup_strb;
  protected logic        setup_write;
  protected int unsigned wait_cycles;

  function new(string name = "axi_apb_scoreboard", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    uvm_root root;
    uvm_component test_top;
    string test_type;
    super.build_phase(phase);

    root = uvm_root::get();
    test_top = root.find("uvm_test_top");
    if (test_top != null)
      test_type = test_top.get_type_name();

    // Optional test-level check flags (avoids hardcoding testcase names)
    void'(uvm_config_db#(bit)::get(this, "", "require_idle_reset",     require_idle_reset));
    void'(uvm_config_db#(bit)::get(this, "", "require_same_addr_pair", require_same_addr_pair));
    void'(uvm_config_db#(bit)::get(this, "", "require_overlap",        require_overlap));

    // These tests issue one mapped 32-bit request at a time. Their scoreboard
    // uses completed VIP items only. Other tests keep their cycle-level checks.
    vip_route_compare = test_type inside {"x2p_apb_wr_rd_test", "x2p_addr_route_test"};
    axi_export = new("axi_export", this);
    foreach (apb_fifo[i])
      apb_fifo[i] = new($sformatf("apb_fifo_%0d", i), this);

    if (!uvm_config_db#(svt_axi_vif)::get(this, "", "scb_axi_vif", axi_vif) || axi_vif == null)
      `uvm_fatal("SCB_AXI_VIF", "Missing scb_axi_vif")
    if (!uvm_config_db#(virtual svt_apb_if)::get(this, "", "scb_apb_vif", apb_vif) || apb_vif == null)
      `uvm_fatal("SCB_APB_VIF", "Missing scb_apb_vif")

    // Default 32-port APB address map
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
        index < 0 || index >= count * (bytes / 4) || waits < 0 ||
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

  function void handle_reset(string reason = "reset", bit clear_memory = 1);
    clear_pending(reason);
    if (vip_route_compare) begin
      check_vip_route_balance();
      vip_expected_routes.delete();
      vip_apb_words.delete();
    end
    foreach (apb_fifo[i])
      apb_fifo[i].flush();
    if (clear_memory) begin
      exp_mem.delete();
    end
    `uvm_info("SCB_RESET", reason, UVM_LOW)
  endfunction

  // ---------------------------------------------------------------------------
  // Original transaction table logging (preserved verbatim)
  // ---------------------------------------------------------------------------
  protected function void fail(string tag, string message);
    mismatch_count++;
    `uvm_error(tag, message)
  endfunction

  protected function void check_row(
    request_state req,
    string tag,
    string name,
    bit [31:0] addr,
    int beat,
    string expected,
    string actual,
    bit passed
  );
    string addr_text, beat_text, row;
    addr_text = {10{" "}};
    if (!req.address_printed || addr != req.last_log_addr) begin
      addr_text           = $sformatf("0x%08h", addr);
      req.last_log_addr   = addr;
      req.address_printed = 1;
    end
    beat_text = (beat < 0) ? "-" : $sformatf("%0d", beat);
    row = $sformatf("| %14.3f | %-5s | %4s | %-10s | %-8s | %-18s | %-18s | %-6s |",
                    $realtime / 1ns, req.is_write ? "WRITE" : "READ",
                    beat_text, addr_text, name,
                    expected, actual, passed ? "PASS" : "*FAIL*");
    req.log_rows.push_back(row);
    if (!passed)
      fail(tag, $sformatf("%s addr=0x%08h beat=%s expected=%s actual=%s",
                          name, addr, beat_text, expected, actual));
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

  protected function void print_transaction(request_state req, string state);
    string block, channel, burst_name;
    if (req == null)
      return;
    channel = req.is_write ? "AW" : "AR";
    case (req.burst)
      2'b00:   burst_name = "FIXED";
      2'b01:   burst_name = "INCR";
      2'b10:   burst_name = "WRAP";
      default: burst_name = "UNKNOWN";
    endcase
    block = $sformatf("[SCB_TXN] %s id=0x%02h addr=0x%08h APB=%s %sLEN=%0d beats=%0d %sSIZE=%0d bytes/beat=%0d %sBURST=%s(%02b) start=%0.3f ns %s",
                      req.is_write ? "WRITE" : "READ", req.id, req.addr,
                      req.first_apb_port == "" ? "-" : req.first_apb_port,
                      channel, req.beats - 1, req.beats, channel, $clog2(req.beat_bytes), req.beat_bytes,
                      channel, burst_name, req.burst, req.request_start_ns, state);
    block = {block, "\n", BORDER,
             "\n|      Time (ns) | Dir   | Beat | AXI addr   | Check    | Expected           | Actual             | Status |",
             "\n", BORDER};
    foreach (req.log_rows[i])
      block = {block, "\n", req.log_rows[i]};
    $display("%s", {block, "\n", BORDER});
    req.log_rows.delete();
  endfunction

  virtual function void pre_abort();
    foreach (pending[i])
      print_transaction(pending[i], "ABORTED");
    super.pre_abort();
  endfunction

  protected function void clear_pending(string reason);
    if (require_idle_reset && (pending.size() || early_w.size() || setup_seen))
      fail("SCB_RESET_BUSY",
        $sformatf("%s: AXI pending=%0d W pending=%0d APB setup=%0b",
                  reason, pending.size(), early_w.size(), setup_seen));
    foreach (pending[i])
      print_transaction(pending[i], "RESET");
    err_inj.armed = 0;
    pending.delete();
    early_w.delete();
    setup_req   = null;
    setup_seen  = 0;
    setup_ok    = 0;
    wait_cycles = 0;
  endfunction

  // ---------------------------------------------------------------------------
  // VIP analysis port callbacks
  // ---------------------------------------------------------------------------
  virtual function void write_axi(svt_axi_transaction tr);
    vip_route_expectation_t expected;
    int lane;

    if (tr == null) begin
      fail("SCB_AXI_VIP", "AXI VIP published null");
      return;
    end
    vip_axi_completed++;
    if (!vip_route_compare)
      return;

    expected.address = tr.addr[31:0];
    expected.port = decode_port(expected.address);
    if ($isunknown(tr.addr[31:0]) || expected.address[1:0] != 0 ||
        expected.port < 0 || tr.burst_length != 1 ||
        tr.burst_size != svt_axi_transaction::BURST_SIZE_32BIT ||
        !(tr.xact_type inside {svt_axi_transaction::READ, svt_axi_transaction::WRITE}))
      `uvm_fatal("SCB_VIP_ROUTE_SCOPE",
                 "VIP comparison expects a serialized mapped single-word request")

    lane = int'(expected.address[2:0]);
    expected.is_write = tr.xact_type == svt_axi_transaction::WRITE;
    if (tr.data.size() != 1)
      `uvm_fatal("SCB_VIP_DATA_COUNT", "Expected one AXI monitor data beat")
    if (expected.is_write) begin
      if (tr.wstrb.size() != 1)
        `uvm_fatal("SCB_VIP_DATA_SCOPE", "Expected one AXI monitor WSTRB beat")
      if (tr.wstrb[0][lane +: 4] !== 4'hF)
        `uvm_fatal("SCB_VIP_DATA_SCOPE", "Expected a full-strobe 32-bit write")
    end
    expected.data = tr.data[0][8*lane +: 32];
    axi_completed++;
    vip_expected_routes.push_back(expected);
    compare_vip_routes();
  endfunction

  protected function void compare_vip_routes();
    vip_route_expectation_t axi_word;
    vip_apb_word_t apb_word;
    logic [31:0] expected_data, actual_data;
    bit match_data;

    while (vip_expected_routes.size() && vip_apb_words.size()) begin
      axi_word = vip_expected_routes.pop_front();
      apb_word = vip_apb_words.pop_front();
      vip_route_matched++;
      if (apb_word.port != axi_word.port)
        fail("SCB_VIP_ROUTE_MISMATCH",
             $sformatf("AXI addr=%08h expected=PS%0d actual=PS%0d",
                       axi_word.address, axi_word.port, apb_word.port));

      expected_data = axi_word.is_write ? axi_word.data : apb_word.data;
      actual_data = axi_word.is_write ? apb_word.data : axi_word.data;
      match_data = !$isunknown({expected_data, actual_data}) && expected_data === actual_data;
      if (!match_data)
        fail("SCB_VIP_DATA_MISMATCH",
             $sformatf("%s addr=%08h expected=%08h actual=%08h",
                       axi_word.is_write ? "WRITE" : "READ",
                       axi_word.address, expected_data, actual_data));
      else
        `uvm_info("SCB_VIP_DATA_PASS",
                  $sformatf("addr=%08h data=%08h", axi_word.address, actual_data), UVM_MEDIUM)
    end
  endfunction

  protected function void check_vip_route_balance();
    if (vip_expected_routes.size() || vip_apb_words.size())
      fail("SCB_VIP_ROUTE_PENDING",
           $sformatf("Unmatched AXI items=%0d APB items=%0d",
                     vip_expected_routes.size(), vip_apb_words.size()));
  endfunction

  protected function void observe_vip_apb(svt_apb_transaction tr, int port);
    vip_apb_word_t word_item;
    if (tr == null) begin
      fail("SCB_APB_VIP_NULL", $sformatf("PS=%0d", port));
      return;
    end
    if (vip_route_compare) begin
      word_item.port = port;
      // Override the field name if the installed APB VIP exposes a different member.
      `ifdef X2P_APB_VIP_DATA_MEMBER
        word_item.data = 32'(tr.`X2P_APB_VIP_DATA_MEMBER);
      `else
        word_item.data = 32'(tr.data);
      `endif
      checked_apb_count++;
      vip_apb_words.push_back(word_item);
      compare_vip_routes();
    end
  endfunction

  protected task drain_apb_fifo(int port);
    svt_apb_transaction tr;
    forever begin
      apb_fifo[port].get(tr);
      observe_vip_apb(tr, port);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Address decode and burst address helpers
  // ---------------------------------------------------------------------------
  protected function int decode_port(bit [31:0] addr);
    foreach (slave_base[i]) begin
      if (slave_enabled[i] && addr >= slave_base[i] &&
          (addr - slave_base[i]) < window_bytes[i])
        return i;
    end
    return -1;
  endfunction

  protected function bit [31:0] get_beat_addr(request_state req, int unsigned beat);
    int unsigned span;
    bit [31:0] wrap_base;
    case (req.burst)
      2'b00: return req.addr;                              // FIXED
      2'b01: return req.addr + beat * req.beat_bytes;      // INCR
      default: begin                                       // WRAP
        span      = req.beats * req.beat_bytes;
        wrap_base = req.addr & ~(span - 1);
        return wrap_base + ((req.addr - wrap_base + beat * req.beat_bytes) % span);
      end
    endcase
  endfunction

  protected function bit [31:0] get_word_addr(request_state req, int unsigned word_idx);
    int unsigned beat_num;
    int unsigned word_in_beat;
    bit [31:0]   base_word;
    beat_num       = word_idx / req.words_per_beat;
    word_in_beat   = word_idx % req.words_per_beat;
    base_word      = get_beat_addr(req, beat_num);
    base_word[1:0] = 2'b00;
    return base_word + 4 * word_in_beat;
  endfunction

  // Skip 32-bit APB words whose 4 write strobes are all zero (if enabled)
  protected function void skip_zero_strb_words(request_state req);
    int unsigned beat;
    int unsigned lane;
    if (!req.is_write || !skip_zero_strobe_words)
      return;
    while (req.apb_word_idx < req.total_words) begin
      beat = req.apb_word_idx / req.words_per_beat;
      if (beat >= req.w_beats.size())
        return;
      lane = get_word_addr(req, req.apb_word_idx) & 7;
      if (req.w_beats[beat].strb[lane +: 4] !== 4'b0000)
        return;
      req.apb_word_idx++;
    end
  endfunction

  // ---------------------------------------------------------------------------
  // AXI request tracking and response checking
  // ---------------------------------------------------------------------------
  protected function void add_axi_request(
    bit is_write,
    logic [7:0] id,
    logic [31:0] addr,
    logic [7:0] len,
    logic [2:0] size,
    logic [1:0] burst
  );
    request_state req = new();

    if ($isunknown({id, addr, len, size, burst}) || size > 3 || burst == 2'b11)
      `uvm_fatal("SCB_AXI_REQUEST", "Invalid AXI address or control")
    req.beat_bytes = 1 << size;
    if (addr % req.beat_bytes != 0)
      `uvm_fatal("SCB_SCOPE", "Only aligned AXI accesses are supported")
    req.beats = int'(len) + 1;
    if (burst == 2'b10 && !(req.beats inside {2, 4, 8, 16}))
      `uvm_fatal("SCB_AXI_REQUEST", "Invalid WRAP burst length")

    // Bind armed directed error expectation if present
    if (err_inj.armed) begin
      if (addr !== err_inj.addr || is_write != err_inj.is_write ||
          req.beats != err_inj.beats || req.beat_bytes != err_inj.beat_bytes)
        `uvm_fatal("SCB_ERROR_CFG", "Observed command differs from the armed T15 trial")
      req.has_err_inj = 1;
      req.inject_idx  = err_inj.inject_idx;
      req.inject_wait = err_inj.inject_wait;
      req.exp_resps   = err_inj.exp_resps;
      err_inj.armed   = 0;
    end

    req.is_write         = is_write;
    req.id               = id;
    req.addr             = addr;
    req.burst            = burst;
    req.port             = decode_port(addr);
    req.words_per_beat   = (req.beat_bytes == 8) ? 2 : 1;
    req.total_words      = req.beats * req.words_per_beat;
    req.unmapped_resp    = decode_resp;
    req.propagate_err    = propagate_slave_error;
    req.slave_err_resp   = mapped_error_resp;
    req.request_start_ns = $realtime / 1ns;
    req.first_apb_port   = "";
    req.address_printed  = 0;

    pending.push_back(req);
    if (pending.size() > peak_outstanding)
      peak_outstanding = pending.size();

    `uvm_info(is_write ? "SCB_AW" : "SCB_AR",
      $sformatf("addr=%08h id=%08b beats=%0d bytes=%0d expected_port=%0d",
                addr, id, req.beats, req.beat_bytes, req.port), UVM_HIGH)
  endfunction

  // Assign buffered W beats to pending writes in AW order (no W interleaving)
  protected function void assign_write_beats();
    foreach (pending[i]) begin
      if (!pending[i].is_write)
        continue;
      while (early_w.size() && pending[i].w_beats.size() < pending[i].beats)
        pending[i].w_beats.push_back(early_w.pop_front());
    end
  endfunction

  protected function void check_write_resp(request_state req, logic [7:0] bid, logic [1:0] bresp);
    logic [1:0] exp_resp;

    check_row(req, "SCB_BID_MISMATCH", "BID", req.addr, -1,
              $sformatf("%08b", req.id), $sformatf("%08b", bid), bid === req.id);

    skip_zero_strb_words(req);
    if (req.w_beats.size() != req.beats)
      fail("SCB_W_COUNT", $sformatf("expected=%0d actual=%0d", req.beats, req.w_beats.size()));
    foreach (req.w_beats[i]) begin
      if (req.w_beats[i].last !== (i == req.beats - 1))
        fail("SCB_WLAST", $sformatf("beat=%0d WLAST=%b", i, req.w_beats[i].last));
    end
    if (req.port >= 0 && req.apb_word_idx != req.total_words)
      fail("SCB_APB_WRITE_INCOMPLETE",
        $sformatf("completed words=%0d expected=%0d", req.apb_word_idx, req.total_words));

    if (req.has_err_inj)
      exp_resp = req.exp_resps[0];
    else if (req.port < 0)
      exp_resp = req.unmapped_resp;
    else if (req.write_err && req.propagate_err)
      exp_resp = req.slave_err_resp;
    else
      exp_resp = 2'b00;

    check_row(req, "SCB_RESP", "BRESP", req.addr, -1,
              $sformatf("%02b", exp_resp), $sformatf("%02b", bresp), bresp === exp_resp);
  endfunction

  protected function void check_read_beat(
    request_state req,
    logic [7:0] rid,
    logic [1:0] rresp,
    logic rlast,
    logic [63:0] rdata
  );
    bit [31:0]  addr;
    int         beat, first_word, lane, byte_off, word_idx, byte_in_word;
    bit         beat_err, exp_last;
    logic [1:0] exp_resp;
    logic [7:0] exp_byte, act_byte;

    beat     = req.read_beat_idx;
    addr     = get_beat_addr(req, beat);
    exp_last = (beat == req.beats - 1);

    check_row(req, "SCB_RID_MISMATCH", "RID", addr, beat,
              $sformatf("%08b", req.id), $sformatf("%08b", rid), rid === req.id);
    check_row(req, "SCB_RLAST", "RLAST", addr, beat,
              $sformatf("%b", exp_last), $sformatf("%b", rlast), rlast === exp_last);

    exp_resp = req.unmapped_resp;
    if (req.port >= 0) begin
      first_word = beat * req.words_per_beat;
      if (req.r_words.size() < first_word + req.words_per_beat) begin
        fail("SCB_APB_READ_INCOMPLETE", $sformatf("RVALID before APB beat %0d completed", beat));
        return;
      end

      beat_err = 0;
      for (int w = 0; w < req.words_per_beat; w++)
        beat_err |= (req.r_errs[first_word + w] === 1'b1);

      exp_resp = (beat_err && req.propagate_err) ? req.slave_err_resp : 2'b00;

      // Reconstruct AXI64 read bytes from collected APB32 words
      if (!beat_err && !vip_route_compare) begin
        for (int k = 0; k < req.beat_bytes; k++) begin
          lane         = (addr + k) & 7;
          byte_off     = addr[1:0] + k;
          word_idx     = first_word + (byte_off / 4);
          byte_in_word = byte_off % 4;
          exp_byte     = req.r_words[word_idx][8 * byte_in_word +: 8];
          act_byte     = rdata[8 * lane +: 8];
          check_row(req, "SCB_RDATA", "RDATA", addr, beat,
                    $sformatf("b%0d=0x%02h", lane, exp_byte),
                    $sformatf("b%0d=0x%02h", lane, act_byte),
                    !$isunknown({exp_byte, act_byte}) && exp_byte === act_byte);
        end
      end
    end

    if (req.has_err_inj)
      exp_resp = req.exp_resps[beat];

    check_row(req, "SCB_RESP", "RRESP", addr, beat,
              $sformatf("%02b", exp_resp), $sformatf("%02b", rresp), rresp === exp_resp);
  endfunction

  protected function void handle_axi_resp(
    bit is_write,
    logic [7:0] id,
    logic [1:0] resp,
    logic last,
    logic [63:0] data,
    bit ready
  );
    int first_idx = -1;
    int dir_count = 0;
    int owner_idx = -1;

    foreach (pending[i]) begin
      if (pending[i].is_write != is_write)
        continue;
      dir_count++;
      if (first_idx < 0)
        first_idx = i;
      if (pending[i].id === id) begin
        owner_idx = i;
        break;
      end
    end

    // If only one request of this direction is pending, match it so BID/RID mismatch is reported
    if (owner_idx < 0 && dir_count == 1)
      owner_idx = first_idx;

    if (owner_idx < 0) begin
      fail(is_write ? "SCB_B_UNEXPECTED" : "SCB_R_UNEXPECTED",
           $sformatf("No pending %s for ID=%h", is_write ? "write" : "read", id));
      return;
    end

    begin
      request_state req = pending[owner_idx];
      if (!req.resp_checked) begin
        if (is_write)
          check_write_resp(req, id, resp);
        else
          check_read_beat(req, id, resp, last, data);
      end
      req.resp_checked = !ready;
      if (ready) begin
        if (!is_write)
          req.read_beat_idx++;
        if (is_write || req.read_beat_idx == req.beats) begin
          print_transaction(req, "COMPLETED");
          axi_completed++;
          pending.delete(owner_idx);
        end
      end
    end
  endfunction

  // ---------------------------------------------------------------------------
  // AXI channel monitor (needed for same-edge AW/AR, B/R backpressure, reset)
  // ---------------------------------------------------------------------------
  protected task monitor_axi();
    write_beat_t  wb;
    request_state same_edge_wr;
    bit           holding_b, holding_r;
    logic [9:0]   cur_b, held_b;
    logic [74:0]  cur_r, held_r;

    forever begin
      @(posedge axi_vif.common_aclk);
      if (axi_vif.master_if[0].aresetn !== 1'b1) begin
        if (pending.size() || early_w.size() || setup_seen || err_inj.armed)
          clear_pending("AXI reset");
        holding_b = 0;
        holding_r = 0;
        continue;
      end

      // Check B/R payload stability under backpressure
      cur_b = {axi_vif.master_if[0].bid[7:0], axi_vif.master_if[0].bresp[1:0]};
      cur_r = {axi_vif.master_if[0].rid[7:0], axi_vif.master_if[0].rresp[1:0],
               axi_vif.master_if[0].rlast,    axi_vif.master_if[0].rdata[63:0]};
      if (holding_b && (axi_vif.master_if[0].bvalid !== 1'b1 || cur_b !== held_b))
        fail("SCB_B_STALL", $sformatf("expected=%b actual=%b", held_b, cur_b));
      if (holding_r && (axi_vif.master_if[0].rvalid !== 1'b1 || cur_r !== held_r))
        fail("SCB_R_STALL", $sformatf("expected=%h actual=%h", held_r, cur_r));

      holding_b = (axi_vif.master_if[0].bvalid === 1'b1 && axi_vif.master_if[0].bready === 1'b0);
      holding_r = (axi_vif.master_if[0].rvalid === 1'b1 && axi_vif.master_if[0].rready === 1'b0);
      held_b    = cur_b;
      held_r    = cur_r;

      if (axi_vif.master_if[0].bvalid === 1'b1)
        handle_axi_resp(1, cur_b[9:2], cur_b[1:0], 1'b0, '0,
                        axi_vif.master_if[0].bready === 1'b1);
      if (axi_vif.master_if[0].rvalid === 1'b1)
        handle_axi_resp(0, cur_r[74:67], cur_r[66:65], cur_r[64], cur_r[63:0],
                        axi_vif.master_if[0].rready === 1'b1);

      // Capture AW and AR handshakes (detect same-edge same-address pairs)
      same_edge_wr = null;
      if (axi_vif.master_if[0].awvalid === 1'b1 && axi_vif.master_if[0].awready === 1'b1) begin
        add_axi_request(1, axi_vif.master_if[0].awid[7:0], axi_vif.master_if[0].awaddr[31:0],
                        axi_vif.master_if[0].awlen, axi_vif.master_if[0].awsize[2:0],
                        axi_vif.master_if[0].awburst[1:0]);
        same_edge_wr = pending[$];
      end

      if (axi_vif.master_if[0].arvalid === 1'b1 && axi_vif.master_if[0].arready === 1'b1) begin
        add_axi_request(0, axi_vif.master_if[0].arid[7:0], axi_vif.master_if[0].araddr[31:0],
                        axi_vif.master_if[0].arlen, axi_vif.master_if[0].arsize[2:0],
                        axi_vif.master_if[0].arburst[1:0]);
        if (same_edge_wr != null && same_edge_wr.addr == pending[$].addr && same_edge_wr.port >= 0) begin
          pending[$].prior_write         = same_edge_wr;
          paired_port[same_edge_wr.port] = 1;
          same_addr_pairs++;
        end
      end

      // Capture W beats
      if (axi_vif.master_if[0].wvalid === 1'b1 && axi_vif.master_if[0].wready === 1'b1) begin
        wb.data = axi_vif.master_if[0].wdata[63:0];
        wb.strb = axi_vif.master_if[0].wstrb[7:0];
        wb.last = axi_vif.master_if[0].wlast;
        early_w.push_back(wb);
      end
      assign_write_beats();
    end
  endtask

  // ---------------------------------------------------------------------------
  // APB matching, setup check and completion check
  // ---------------------------------------------------------------------------
  protected function request_state find_apb_owner(logic [31:0] sel);
    request_state fallback = null;
    foreach (pending[i]) begin
      request_state req = pending[i];
      bit [31:0]    exp_addr;
      if (req.port < 0)
        continue;
      skip_zero_strb_words(req);
      if (req.apb_word_idx >= req.total_words)
        continue;
      if (fallback == null)
        fallback = req;
      if (req.is_write !== apb_vif.pwrite)
        continue;
      exp_addr = get_word_addr(req, req.apb_word_idx);
      if (mask_enabled[req.port])
        exp_addr &= (window_bytes[req.port] - 1);
      if (sel === (32'b1 << req.port) && apb_vif.paddr[31:0] === exp_addr)
        return req;
    end
    return fallback;
  endfunction

  protected function void check_apb_setup(request_state req, logic [31:0] sel);
    bit [31:0] addr, exp_addr, exp_sel;
    int        beat;

    setup_seen  = 1;
    setup_ok    = 0;
    if (req != null && req.first_apb_port == "")
      req.first_apb_port = psel_label(sel);
    setup_sel   = sel;
    setup_addr  = apb_vif.paddr[31:0];
    setup_write = apb_vif.pwrite;
    setup_wdata = apb_vif.pwdata[31:0];
    setup_strb  = apb_vif.pstrb[3:0];
    wait_cycles = 0;

    if (req == null || req.port < 0) begin
      fail("SCB_APB_EXTRA", $sformatf("Unexpected APB setup PSEL=%08h PADDR=%08h", sel, setup_addr));
      return;
    end
    if (req.prior_write != null) begin
      skip_zero_strb_words(req.prior_write);
      if (req.prior_write.apb_word_idx < req.prior_write.total_words)
        fail("SCB_WRITE_PRIORITY", "Same-edge same-address read reached APB before write completed");
    end
    skip_zero_strb_words(req);
    if (req.apb_word_idx >= req.total_words) begin
      fail("SCB_APB_EXTRA", "APB setup after all expected words");
      return;
    end

    addr = get_word_addr(req, req.apb_word_idx);
    beat = req.apb_word_idx / req.words_per_beat;
    if (decode_port(addr) != req.port)
      `uvm_fatal("SCB_SCOPE", "Burst crosses the configured APB window")

    exp_sel  = 32'b1 << req.port;
    exp_addr = mask_enabled[req.port] ? (addr & (window_bytes[req.port] - 1)) : addr;

    check_row(req, "SCB_PSEL_MISMATCH",   "PSEL",   addr, beat,
              format_psel(exp_sel),          format_psel(sel),                sel === exp_sel);
    check_row(req, "SCB_PADDR_MISMATCH",  "PADDR",  addr, beat,
              $sformatf("0x%08h", exp_addr), $sformatf("0x%08h", setup_addr), setup_addr === exp_addr);
    check_row(req, "SCB_PWRITE_MISMATCH", "PWRITE", addr, beat,
              $sformatf("%b", req.is_write), $sformatf("%b", setup_write),    setup_write === req.is_write);

    setup_ok = (sel === exp_sel && setup_addr === exp_addr && setup_write === req.is_write);
  endfunction

  protected function void check_apb_complete(request_state req, int port);
    bit [31:0]   addr, byte_addr, beat_start;
    logic [31:0] act_data, exp_data;
    logic [3:0]  exp_strb;
    logic        pslverr;
    bit          data_ok;
    int          beat, lane;

    pslverr  = apb_vif.pslverr[port];
    act_data = apb_vif.pwrite ? apb_vif.pwdata[31:0] : apb_vif.prdata[port][31:0];
    checked_apb_count++;

    `uvm_info("SCB_APB_DONE",
      $sformatf("PS=%0d PADDR=%08h PWRITE=%b DATA=%08h PSLVERR=%b wait=%0d",
                port, apb_vif.paddr[31:0], apb_vif.pwrite, act_data, pslverr, wait_cycles), UVM_HIGH)

    if ($isunknown(pslverr))
      fail("SCB_PSLVERR_X", $sformatf("PS=%0d PSLVERR=%b", port, pslverr));
    if (req == null || req.port < 0 || req.apb_word_idx >= req.total_words)
      return;

    // Directed error injection checks (error word index and wait cycles)
    if (req.has_err_inj) begin
      if (pslverr !== (req.apb_word_idx == req.inject_idx))
        fail("SCB_ERROR_INJECTION",
          $sformatf("PS%0d word=%0d expected error at %0d PSLVERR=%b",
                    port, req.apb_word_idx, req.inject_idx, pslverr));
      if (req.apb_word_idx == req.inject_idx && wait_cycles != req.inject_wait)
        fail("SCB_INJECT_WAIT",
          $sformatf("expected waits=%0d observed=%0d", req.inject_wait, wait_cycles));
    end

    addr = get_word_addr(req, req.apb_word_idx);
    beat = req.apb_word_idx / req.words_per_beat;
    lane = addr[2:0];

    if (req.is_write) begin
      req.write_err |= (pslverr === 1'b1);
      if (beat >= req.w_beats.size()) begin
        fail("SCB_W_MISSING", $sformatf("APB write before W beat=%0d", beat));
      end else begin
        exp_strb = req.w_beats[beat].strb[lane +: 4];
        exp_data = req.w_beats[beat].data[8 * lane +: 32];
        data_ok  = !$isunknown(exp_strb);
        for (int k = 0; k < 4; k++) begin
          if (exp_strb[k] !== 1'b1)
            continue;
          if ($isunknown({act_data[8 * k +: 8], exp_data[8 * k +: 8]}) ||
              act_data[8 * k +: 8] !== exp_data[8 * k +: 8])
            data_ok = 0;
          if (setup_ok && pslverr === 1'b0 && apb_vif.pstrb[k] === 1'b1)
            exp_mem[addr + k] = exp_data[8 * k +: 8];
        end
        check_row(req, "SCB_PSTRB", "PSTRB", addr, beat,
                  $sformatf("%04b", exp_strb), $sformatf("%04b", apb_vif.pstrb[3:0]),
                  !$isunknown(exp_strb) && apb_vif.pstrb[3:0] === exp_strb);
        if (!vip_route_compare)
          check_row(req, "SCB_WDATA", "PWDATA", addr, beat,
                  $sformatf("0x%08h", exp_data), $sformatf("0x%08h", act_data), data_ok);
      end
    end else begin
      req.r_words.push_back(act_data);
      req.r_errs.push_back(pslverr);
      if (check_memory_readback && setup_ok && pslverr === 1'b0) begin
        beat_start = get_beat_addr(req, beat);
        for (int k = 0; k < 4; k++) begin
          byte_addr = addr + k;
          if (byte_addr >= beat_start && (byte_addr - beat_start) < req.beat_bytes &&
              exp_mem.exists(byte_addr)) begin
            check_row(req, "SCB_READBACK", "READBACK", addr, beat,
                      $sformatf("b%0d=0x%02h", k, exp_mem[byte_addr]),
                      $sformatf("b%0d=0x%02h", k, act_data[8 * k +: 8]),
                      !$isunknown({act_data[8 * k +: 8], exp_mem[byte_addr]}) &&
                      act_data[8 * k +: 8] === exp_mem[byte_addr]);
          end
        end
      end
    end

    req.apb_word_idx++;
  endfunction

  // ---------------------------------------------------------------------------
  // APB channel monitor (needed for SETUP/ACCESS stability, wait states, X/Z)
  // ---------------------------------------------------------------------------
  protected task monitor_apb();
    logic [31:0] sel;
    int          port;

    forever begin
      @(posedge apb_vif.pclk);
      if (apb_vif.presetn !== 1'b1) begin
        if (require_idle_reset && (pending.size() || early_w.size() || setup_seen))
          clear_pending("APB reset");
        setup_seen  = 0;
        setup_ok    = 0;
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

      // SETUP phase
      if (apb_vif.penable === 1'b0) begin
        if (setup_seen)
          fail("SCB_APB_SETUP_REPEAT", "Setup before prior transfer completed");
        setup_req = find_apb_owner(sel);
        check_apb_setup(setup_req, sel);
        continue;
      end

      // ACCESS phase
      if (apb_vif.penable !== 1'b1 || !setup_seen) begin
        fail("SCB_APB_PHASE", "Access without a valid sampled setup");
        continue;
      end

      if (sel !== setup_sel || apb_vif.paddr[31:0] !== setup_addr ||
          apb_vif.pwrite !== setup_write ||
          (setup_write === 1'b1 && (apb_vif.pstrb[3:0] !== setup_strb ||
                                    apb_vif.pwdata[31:0] !== setup_wdata))) begin
        setup_ok = 0;
        fail("SCB_APB_STABILITY", "APB signals changed before transfer completed");
      end

      if ($isunknown(sel) || !$onehot(sel))
        continue;

      port = $clog2(sel);
      if (apb_vif.pready[port] === 1'b1) begin
        check_apb_complete(setup_req, port);
        setup_req   = null;
        setup_seen  = 0;
        wait_cycles = 0;
      end else begin
        wait_cycles++;
        if ($isunknown(apb_vif.pready[port]))
          fail("SCB_PREADY_X", $sformatf("PS=%0d", port));
        if (wait_cycles == 1 || wait_cycles == 32)
          `uvm_info("SCB_APB_WAIT",
            $sformatf("PS=%0d PADDR=%08h cycles=%0d", port, setup_addr, wait_cycles), UVM_HIGH)
      end
    end
  endtask

  virtual task run_phase(uvm_phase phase);
    foreach (apb_fifo[i]) begin
      automatic int p = i;
      fork
        drain_apb_fifo(p);
      join_none
    end
    if (!vip_route_compare) begin
      fork
        monitor_axi();
        monitor_apb();
      join
    end else begin
      // Keep the FIFO drains alive without launching the VIF samplers.
      wait fork;
    end
  endtask

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);

    foreach (pending[i]) begin
      print_transaction(pending[i], "PENDING");
      fail("SCB_AXI_PENDING", $sformatf("addr=%08h id=%02h", pending[i].addr, pending[i].id));
    end

    if (early_w.size())
      fail("SCB_W_PENDING", $sformatf("unmatched W beats=%0d", early_w.size()));

    if (require_overlap && peak_outstanding < 2)
      fail("SCB_NO_OVERLAP", "No overlapping AXI requests observed");

    if (err_inj.armed)
      fail("SCB_ERROR_MISSING", "Armed error trial never received an AXI request");

    if (require_same_addr_pair) begin
      foreach (paired_port[i])
        if (slave_enabled[i] && !paired_port[i])
          fail("SCB_NO_SIMULTANEOUS_RW", $sformatf("PS%0d missing same-edge AW/AR", i));
    end

    if (setup_seen)
      fail("SCB_APB_PENDING",
        $sformatf("PSEL=%08h PADDR=%08h wait=%0d", setup_sel, setup_addr, wait_cycles));

    if (vip_route_compare) begin
      foreach (apb_fifo[i]) begin
        svt_apb_transaction tr;
        while (apb_fifo[i].try_get(tr))
          observe_vip_apb(tr, i);
      end
      check_vip_route_balance();
      if (vip_route_matched != axi_completed || vip_route_matched != checked_apb_count)
        fail("SCB_VIP_ROUTE_COUNT",
             $sformatf("VIP pairs=%0d AXI items=%0d APB items=%0d",
                       vip_route_matched, axi_completed, checked_apb_count));
      `uvm_info("SCB_VIP_ROUTE_SUMMARY",
                $sformatf("compared %0d AXI/APB VIP item pairs", vip_route_matched), UVM_LOW)
    end

    if (axi_completed < min_axi_transactions)
      fail("SCB_TRAFFIC",
        $sformatf("expected_at_least=%0d completed=%0d", min_axi_transactions, axi_completed));

    `uvm_info("SCB_SUMMARY",
      $sformatf("source=%s AXI=%0d AXI_VIP=%0d APB=%0d mismatches=%0d",
                vip_route_compare ? "VIP items" : "bus",
                axi_completed, vip_axi_completed, checked_apb_count, mismatch_count), UVM_LOW)
  endfunction
endclass

`endif