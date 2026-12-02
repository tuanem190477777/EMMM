`ifndef X2P_RESET_AFTER_TRAFFIC_SEQ_SV
`define X2P_RESET_AFTER_TRAFFIC_SEQ_SV

class x2p_reset_after_traffic_seq extends x2p_burst_seq_base;
  `uvm_object_utils(x2p_reset_after_traffic_seq)

  bit [31:0] data_pattern;
  bit [7:0] first_id;

  function new(string name = "x2p_reset_after_traffic_seq");
    super.new(name);
  endfunction

  protected virtual task run_scenario();
    data_t payload[] = new[1];
    strobe_t strobes[] = new[1];
    strobes[0] = 8'h0F;

    for (int ps = 0; ps < 32; ps++) begin
      bit [31:0] addr;
      if (ps < 27)
        addr = 32'hA400_0000 + ps * 32'h0010_0000;
      else
        addr = 32'h99B0_0000 + (ps - 27) * 32'h0010_0000;

      payload[0] = {32'b0, data_pattern ^ ps};
      write_words(addr, 4, INCR, first_id + 8'(ps), payload, strobes);
      read_words(addr, 4, INCR, 1, first_id + 8'd32 + 8'(ps));
    end
  endtask
endclass

`endif
