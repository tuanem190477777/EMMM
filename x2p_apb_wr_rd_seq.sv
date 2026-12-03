`ifndef X2P_APB_WR_RD_SEQ_SV
`define X2P_APB_WR_RD_SEQ_SV

class x2p_apb_wr_rd_seq extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_apb_wr_rd_seq)

  function new(string name = "x2p_apb_wr_rd_seq");
    super.new(name);
  endfunction

  virtual task body();
    data_t payload[] = new[1];
    strobe_t strobes[] = new[1];

    payload[0] = 64'h0000_0000_1234_56A5;
    strobes[0] = 8'h0F;

    `uvm_info("X2P_T1_WRITE",
      $sformatf("addr=0x%08h id=0xE5 data=0x%08h", access_addr, payload[0][31:0]),
      UVM_LOW)
    write_words(access_addr, 4, INCR, 8'hE5, payload, strobes);
    `uvm_info("X2P_T1_READ", $sformatf("addr=0x%08h id=0xA6", access_addr), UVM_LOW)
    read_words(access_addr, 4, INCR, 1, 8'hA6);
  endtask
endclass

`endif
