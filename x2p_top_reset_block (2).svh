// Paste inside top.sv in place of the two original reset initial blocks.
task automatic reset_both();
  apb_reset_i.presetn = 1'b0;
  axi_reset_i.reset   = 1'b0;
  fork
    begin
      repeat (5) @(posedge pclk);
      apb_reset_i.presetn <= 1'b1;
    end
    begin
      repeat (5) @(posedge aclk);
      axi_reset_i.reset <= 1'b1;
    end
  join
  wait (apb_reset_i.presetn === 1'b1 && axi_reset_i.reset === 1'b1);
endtask

initial begin : reset_control
  uvm_pkg::uvm_event reset_request;
  uvm_pkg::uvm_event reset_done;
  reset_request = uvm_pkg::uvm_event_pool::get_global("x2p_reset_request");
  reset_done = uvm_pkg::uvm_event_pool::get_global("x2p_reset_done");

  reset_both();
  forever begin
    reset_request.wait_trigger();
    reset_both();
    reset_done.trigger();
  end
end
