`ifndef X2P_ID_ASSOC_SEQ_SV
`define X2P_ID_ASSOC_SEQ_SV

// A child issues exactly one request. Concurrent children have independent
// req/rsp handles and UVM response queues, even when their AXI IDs match.
class x2p_id_assoc_one_req extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_id_assoc_one_req)

  bit is_write;
  bit [7:0] bus_id;
  bit [31:0] word_data;

  function new(string name = "x2p_id_assoc_one_req");
    super.new(name);
  endfunction

  virtual task body();
    bit write_request = is_write;
    bit [31:0] target_addr = access_addr;
    bit [7:0] target_id = bus_id;
    bit [63:0] write_data = {32'b0, word_data};

    fork : request_or_timeout
      begin
        `uvm_do_with(req, {
          addr         == local::target_addr;
          id           == local::target_id;
          burst_type   == svt_axi_transaction::INCR;
          burst_size   == svt_axi_transaction::BURST_SIZE_32BIT;
          burst_length == 1;

          if (local::write_request) {
            xact_type        == svt_axi_transaction::WRITE;
            data_before_addr == 0;
            data.size()      == 1;
            data[0]          == local::write_data;
            wstrb.size()     == 1;
            wstrb[0]         == 8'h0F;
          } else {
            xact_type        == svt_axi_transaction::READ;
          }
        })

        get_response(rsp);
        if (rsp == null)
          `uvm_fatal("X2P_RSP", "VIP returned a null response")
        else if (write_request) begin
          if (rsp.bresp !== svt_axi_transaction::OKAY)
            `uvm_error("X2P_BRESP", $sformatf("addr=%08h expected OKAY, got %0h",
                                             target_addr, rsp.bresp))
        end else begin
          if (rsp.rresp.size() != 1)
            `uvm_error("X2P_R_COUNT", $sformatf("addr=%08h expected 1 beat, got %0d",
                                               target_addr, rsp.rresp.size()))
          else if (rsp.rresp[0] !== svt_axi_transaction::OKAY)
            `uvm_error("X2P_RRESP", $sformatf("addr=%08h expected OKAY, got %0h",
                                             target_addr, rsp.rresp[0]))
        end
      end
      begin
        #(response_timeout);
        `uvm_fatal("X2P_TIMEOUT", $sformatf("addr=%08h id=%02h timed out after %0t",
                                           target_addr, target_id, response_timeout))
      end
    join_any
    disable request_or_timeout;
  endtask
endclass

class x2p_id_assoc_seq extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_id_assoc_seq)
  localparam int WRITE_DEPTH = 4;
  localparam int REQUESTS_PER_SLAVE = WRITE_DEPTH + 4;
  svt_axi_vif axi_vif;

  function new(string name = "x2p_id_assoc_seq");
    super.new(name);
  endfunction

  protected task issue_one(string label, bit wr, bit [31:0] addr,
                           bit [7:0] id, bit [31:0] value = 0);
    x2p_id_assoc_one_req child;
    child = x2p_id_assoc_one_req::type_id::create(label);
    child.is_write = wr;
    child.access_addr = addr;
    child.bus_id = id;
    child.word_data = value;
    child.response_timeout = response_timeout;
    child.start(m_sequencer, this);
  endtask

  // Scan the default map once, independently of the base sequence's body.
  virtual task body();
    if (axi_vif == null)
      `uvm_fatal("T8_AXI_VIF", "Pass the AXI interface to the sequence before start")

    for (int ps = 0; ps < 32; ps++) begin
      access_addr = slave_base_for(ps);
      run_scenario();
    end
  endtask

  // The pair runs alone on the AXI interface. Check whether all
  // target address handshakes occurred before the first response completed.
  protected task watch_pair(bit wr, ref bit overlapped);
    bit [WRITE_DEPTH-1:0] write_seen;
    bit first_addr_seen, second_addr_seen, response_seen;
    logic [31:0] addr;
    logic [7:0] id;
    forever begin
      @(posedge axi_vif.common_aclk);
      if (wr) begin
        if (axi_vif.master_if[0].bvalid === 1'b1 &&
            axi_vif.master_if[0].bready === 1'b1)
          response_seen = 1;
        if (axi_vif.master_if[0].awvalid === 1'b1 &&
            axi_vif.master_if[0].awready === 1'b1) begin
          addr = axi_vif.master_if[0].awaddr[31:0];
          id = axi_vif.master_if[0].awid[7:0];
          for (int i = 0; i < WRITE_DEPTH; i++)
            if (addr === (access_addr + 8*i) && id === (8'h21 + 8'(i)))
              write_seen[i] = 1;
        end
      end else begin
        if (axi_vif.master_if[0].rvalid === 1'b1 &&
            axi_vif.master_if[0].rready === 1'b1 &&
            axi_vif.master_if[0].rlast === 1'b1)
          response_seen = 1;
        if (axi_vif.master_if[0].arvalid === 1'b1 &&
            axi_vif.master_if[0].arready === 1'b1 &&
            axi_vif.master_if[0].arid === 8'h42) begin
          addr = axi_vif.master_if[0].araddr[31:0];
          if (addr === access_addr) first_addr_seen = 1;
          if (addr === (access_addr + 32'd8)) second_addr_seen = 1;
        end
      end
      if (!response_seen && (wr ? (&write_seen) : (first_addr_seen && second_addr_seen)))
        overlapped = 1;
    end
  endtask

  protected task issue_pair(bit wr);
    bit overlapped = 0;
    fork : pair_and_observer
      watch_pair(wr, overlapped);
      begin
        if (wr) begin
          // All children submit independent requests to the same VIP sequencer.
          for (int i = 0; i < WRITE_DEPTH; i++) begin
            automatic int index = i;
            fork
              issue_one($sformatf("write_%0d", index), 1, access_addr + 8*index,
                        8'h21 + 8'(index), 32'h1357_9BDF ^ index);
            join_none
          end
          wait fork;
        end else begin
          fork
            issue_one("read_a", 0, access_addr,     8'h42);
            issue_one("read_b", 0, access_addr + 8, 8'h42);
          join
        end
      end
    join_any
    disable pair_and_observer;

    if (!overlapped)
      `uvm_error("T8_OUTSTANDING_NOT_EXERCISED",
        $sformatf("base=%08h pair=%s", access_addr,
                  wr ? "four different-ID writes" : "two same-ID reads"))
  endtask

  protected virtual task run_scenario();
    issue_pair(1);
    issue_pair(0);
    issue_one("rewrite_b", 1, access_addr + 8, 8'h21, 32'hCAFE_0123);
    issue_one("readback_b", 0, access_addr + 8, 8'hA6);
  endtask
endclass

`endif
