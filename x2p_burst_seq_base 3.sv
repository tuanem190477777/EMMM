`ifndef X2P_BURST_SEQ_BASE_SV
`define X2P_BURST_SEQ_BASE_SV

class x2p_burst_seq_base extends svt_axi_master_base_sequence;
  `uvm_object_utils(x2p_burst_seq_base)

  typedef bit [63:0] data_t;
  typedef bit [7:0] strobe_t;
  typedef enum {FIXED, INCR, WRAP} burst_t;

  bit [31:0] access_addr = 32'hA410_0000;
  localparam int NUM_APB_SLAVES = 32;
  bit scan_all_slaves;
  time response_timeout = 1ms;
  protected int response_ready_delay;

  function new(string name = "x2p_burst_seq_base");
    super.new(name);
  endfunction

  protected task transfer(bit write_access, bit [31:0] address,
                          int unsigned bytes, burst_t burst,
                          int unsigned beats, bit [7:0] axi_id,
                          svt_axi_transaction::resp_type_enum expected_response,
                          data_t payload[], strobe_t strobes[]);
    if (write_access && (payload.size() != beats || strobes.size() != beats))
      `uvm_fatal("X2P_STIMULUS", "Write data and strobes must cover every beat")

    // The inner fork keeps disable fork local to this request and its timer.
    fork
      begin
        fork
          begin
            `uvm_create(req)
            start_item(req);
            if (!req.randomize() with {
              if (local::write_access)
                xact_type == svt_axi_transaction::WRITE;
              else
                xact_type == svt_axi_transaction::READ;
              addr == local::address;
              id == local::axi_id;
              burst_length == local::beats;
              if (local::burst == x2p_burst_seq_base::FIXED)
                burst_type == svt_axi_transaction::FIXED;
              else if (local::burst == x2p_burst_seq_base::WRAP)
                burst_type == svt_axi_transaction::WRAP;
              else
                burst_type == svt_axi_transaction::INCR;
              if (local::bytes == 1)
                burst_size == svt_axi_transaction::BURST_SIZE_8BIT;
              else if (local::bytes == 2)
                burst_size == svt_axi_transaction::BURST_SIZE_16BIT;
              else if (local::bytes == 4)
                burst_size == svt_axi_transaction::BURST_SIZE_32BIT;
              else
                burst_size == svt_axi_transaction::BURST_SIZE_64BIT;
              if (local::response_ready_delay > 0) {
                if (local::write_access)
                  bready_delay == local::response_ready_delay;
                else {
                  rready_delay.size() == local::beats;
                  foreach (rready_delay[beat])
                    rready_delay[beat] == local::response_ready_delay;
                }
              }
              if (local::write_access) {
                data_before_addr == 0;
                data.size() == local::beats;
                wstrb.size() == local::beats;
                foreach (data[i]) data[i] == local::payload[i];
                foreach (wstrb[i]) wstrb[i] == local::strobes[i];
              }
            }) begin
              `uvm_fatal("X2P_RAND", $sformatf("addr=%08h beats=%0d bytes=%0d",
                                              address, beats, bytes))
            end
            `uvm_info("X2P_REQ",
                      $sformatf("%s addr=%08h id=%02h burst=%s bytes=%0d beats=%0d",
                                write_access ? "WRITE" : "READ",
                                address, axi_id, burst.name(), bytes, beats),
                      UVM_LOW)
            finish_item(req);
            get_response(rsp);
            if (rsp == null)
              `uvm_fatal("X2P_RSP", "VIP returned a null response")

            if (write_access) begin
              if (rsp.bresp !== expected_response)
                `uvm_error("X2P_BRESP",
                           $sformatf("addr=%08h expected=%s actual=%s", address,
                                     expected_response.name(), rsp.bresp.name()))
            end
            else begin
              if (rsp.rresp.size() != beats)
                `uvm_error("X2P_R_COUNT",
                           $sformatf("addr=%08h expected=%0d actual=%0d",
                                     address, beats, rsp.rresp.size()))
              foreach (rsp.rresp[i])
                if (rsp.rresp[i] !== expected_response)
                  `uvm_error("X2P_RRESP",
                             $sformatf("addr=%08h beat=%0d expected=%s actual=%s",
                                       address, i, expected_response.name(),
                                       rsp.rresp[i].name()))
            end
          end
          begin
            #(response_timeout);
            `uvm_fatal("X2P_TIMEOUT",
                       $sformatf("%s addr=%08h id=%02h beats=%0d timed out after %0t",
                                 write_access ? "WRITE" : "READ",
                                 address, axi_id, beats, response_timeout))
          end
        join_any
        disable fork;
      end
    join
  endtask

  protected task write_words(bit [31:0] address, int unsigned bytes,
                            burst_t burst, bit [7:0] axi_id,
                            data_t payload[], strobe_t strobes[],
                            svt_axi_transaction::resp_type_enum response =
                                svt_axi_transaction::OKAY);
    transfer(1, address, bytes, burst, payload.size(), axi_id,
             response, payload, strobes);
  endtask

  protected task read_words(bit [31:0] address, int unsigned bytes,
                           burst_t burst, int unsigned beats, bit [7:0] axi_id,
                           svt_axi_transaction::resp_type_enum response =
                               svt_axi_transaction::OKAY);
    data_t unused_payload[];
    strobe_t unused_strobes[];
    transfer(0, address, bytes, burst, beats, axi_id, response,
             unused_payload, unused_strobes);
  endtask

  protected task write_then_read(bit [31:0] address, int unsigned bytes,
                                 burst_t burst, int unsigned beats,
                                 bit [7:0] write_id, bit [7:0] read_id);
    data_t payload[];
    strobe_t strobes[];
    bit [7:0] first_byte;
    first_byte = 8'($urandom);
    payload = new[beats];
    strobes = new[beats];
    foreach (payload[i]) begin
      payload[i] = {$urandom, $urandom};
      payload[i][7:0] = first_byte + 8'(i);
      if (bytes == 8 && payload[i][63:32] == payload[i][31:0])
        payload[i][63:32] = ~payload[i][31:0];
      if (bytes < 8) payload[i] &= (64'h1 << (8*bytes)) - 1;
      strobes[i] = strobe_t'((1 << bytes) - 1);
    end
    write_words(address, bytes, burst, write_id, payload, strobes);
    read_words(address, bytes, burst, beats, read_id);
  endtask

  protected virtual task run_scenario();
    write_then_read(access_addr, 4, INCR, 1, 8'hE5, 8'hA6);
  endtask

  static function bit [31:0] slave_base_for(int unsigned ps);
    if (ps < 27)
      return 32'hA400_0000 + ps * 32'h0010_0000;
    return 32'h99B0_0000 + (ps - 27) * 32'h0010_0000;
  endfunction

  virtual task body();
    int unsigned first_ps;
    int unsigned slave_count;

    super.body();

    slave_count = scan_all_slaves ? NUM_APB_SLAVES : 1;
    first_ps = scan_all_slaves ? 0 : $urandom_range(NUM_APB_SLAVES - 1, 0);
    for (int unsigned ps = first_ps; ps < first_ps + slave_count; ps++) begin
      access_addr = slave_base_for(ps);
      `uvm_info("X2P_TARGET",
                $sformatf("PS%0d AXI base=0x%08h", ps, access_addr),
                UVM_LOW)
      run_scenario();
    end
  endtask
endclass

`endif
