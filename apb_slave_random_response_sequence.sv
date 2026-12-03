`ifndef GUARD_APB_SLAVE_RANDOM_RESPONSE_SEQUENCE_SV
`define GUARD_APB_SLAVE_RANDOM_RESPONSE_SEQUENCE_SV

// T15 arms one serialized AXI request at a time.
class x2p_apb_error_trial;
  static bit armed;
  static int index;
  static int waits;
  static int words_seen;

  static function void arm(int error_index, int wait_cycles);
    if (armed)
      `uvm_fatal("X2P_APB_INJECT_STATE", "Previous APB error trial is still armed")
    index = error_index;
    waits = wait_cycles;
    words_seen = 0;
    armed = 1'b1;
  endfunction

  static function void disarm(int expected_words);
    if (words_seen != expected_words)
      `uvm_error("X2P_APB_INJECT_COUNT",
        $sformatf("Expected APB requests=%0d observed=%0d", expected_words, words_seen))
    armed = 1'b0;
  endfunction
endclass

class apb_slave_random_response_sequence extends svt_apb_slave_base_sequence;
  `uvm_object_utils(apb_slave_random_response_sequence)

  function new(string name = "apb_slave_random_response_sequence");
    super.new(name);
  endfunction

  virtual task body();
    bit inject_error;
    bit force_apb_wait;
    int wait_count;

    force_apb_wait = $test$plusargs("X2P_BACKPRESSURE_APB");
    forever begin
      p_sequencer.response_request_port.peek(req);
      if (req.cfg == null)
        req.cfg = cfg;

      if (x2p_apb_error_trial::armed || force_apb_wait) begin
        inject_error = 1'b0;
        wait_count = 3;
        if (x2p_apb_error_trial::armed) begin
          inject_error = x2p_apb_error_trial::words_seen == x2p_apb_error_trial::index;
          x2p_apb_error_trial::words_seen++;
          wait_count = 0;
          if (inject_error)
            wait_count = x2p_apb_error_trial::waits;
        end
        if (x2p_apb_error_trial::armed) begin
          start_item(req);
          if (!req.randomize() with {
            pslverr_enable == local::inject_error;
            num_wait_cycles == local::wait_count;
          })
            `uvm_fatal("X2P_APB_INJECT_RAND",
              $sformatf("sequencer=%s word=%0d requested PSLVERR=%b waits=%0d",
                p_sequencer.get_full_name(), x2p_apb_error_trial::words_seen - 1,
                inject_error, wait_count))
          `uvm_info("X2P_APB_INJECT_RSP",
            $sformatf("sequencer=%s word=%0d pslverr_enable=%b num_wait_cycles=%0d",
              p_sequencer.get_full_name(), x2p_apb_error_trial::words_seen - 1,
              req.pslverr_enable, req.num_wait_cycles), UVM_LOW)
          finish_item(req);
        end else begin
          `ifndef SVT_UVM_1800_2_2017_OR_HIGHER
            `uvm_rand_send_with(req, {
              pslverr_enable == 1'b0;
              num_wait_cycles == 3;
            })
          `else
            `uvm_rand_send(req,, {
              pslverr_enable == 1'b0;
              num_wait_cycles == 3;
            })
          `endif
        end
      end else begin
        `ifndef SVT_UVM_1800_2_2017_OR_HIGHER
          `uvm_rand_send_with(req, { pslverr_enable == 1'b0; })
        `else
          `uvm_rand_send(req,, { pslverr_enable == 1'b0; })
        `endif
      end
    end
  endtask
endclass
`endif
