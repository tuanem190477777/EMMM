class apb_reg_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(apb_reg_scoreboard)

    uvm_analysis_imp #(apb_master_transaction, apb_reg_scoreboard) analysis_export;
    virtual apb_master_if vif;

    localparam logic [31:0] BAM0_ADDR     = 32'h0000_0000;
    localparam logic [31:0] IR_ADDR       = 32'h0000_0080;
    localparam logic [31:0] FEATURE1_ADDR = 32'h0000_0084;
    localparam logic [31:0] FEATURE2_ADDR = 32'h0000_0088;
    localparam logic [31:0] REVISION_ADDR = 32'h0000_0090;

    localparam logic [31:0] BAM0_RW_MASK       = 32'hFFF0_FFC1;
    localparam logic [31:0] BAMSN_RW_MASK      = 32'hFFFF_FFE1;
    localparam logic [31:0] BAM_RESERVED_MASK = 32'h0000_001E;
    localparam logic [31:0] IR_RESET          = 32'h0000_0002;
    localparam logic [31:0] IR_RW_MASK        = 32'h0000_0003;

    localparam logic [31:0] BAM0_HWCFG = 32'hA400_0021;
    localparam logic [31:0] BAMS1_HWCFG = 32'hA410_0021;
    localparam logic [31:0] BAMS2_HWCFG = 32'hA420_0021;
    localparam logic [31:0] BAMS3_HWCFG = 32'hA430_0021;
    localparam logic [31:0] BAMS4_HWCFG = 32'hA440_0021;
    localparam logic [31:0] BAMS5_HWCFG = 32'hA450_0021;
    localparam logic [31:0] BAMS6_HWCFG = 32'hA460_0021;
    localparam logic [31:0] BAMS7_HWCFG = 32'hA470_0021;
    localparam logic [31:0] BAMS8_HWCFG = 32'hA480_0021;
    localparam logic [31:0] BAMS9_HWCFG = 32'hA490_0021;
    localparam logic [31:0] BAMS10_HWCFG = 32'hA4A0_0021;
    localparam logic [31:0] BAMS11_HWCFG = 32'hA4B0_0021;
    localparam logic [31:0] BAMS12_HWCFG = 32'hA4C0_0021;
    localparam logic [31:0] BAMS13_HWCFG = 32'hA4D0_0021;
    localparam logic [31:0] BAMS14_HWCFG = 32'hA4E0_0021;
    localparam logic [31:0] BAMS15_HWCFG = 32'hA4F0_0021;
    localparam logic [31:0] BAMS16_HWCFG = 32'hA500_0021;
    localparam logic [31:0] BAMS17_HWCFG = 32'hA510_0021;
    localparam logic [31:0] BAMS18_HWCFG = 32'hA520_0021;
    localparam logic [31:0] BAMS19_HWCFG = 32'hA530_0021;
    localparam logic [31:0] BAMS20_HWCFG = 32'hA540_0021;
    localparam logic [31:0] BAMS21_HWCFG = 32'hA550_0021;
    localparam logic [31:0] BAMS22_HWCFG = 32'hA560_0021;
    localparam logic [31:0] BAMS23_HWCFG = 32'hA570_0021;
    localparam logic [31:0] BAMS24_HWCFG = 32'hA580_0021;
    localparam logic [31:0] BAMS25_HWCFG = 32'hA590_0021;
    localparam logic [31:0] BAMS26_HWCFG = 32'hA5A0_0021;
    localparam logic [31:0] BAMS27_HWCFG = 32'h99B0_0021;
    localparam logic [31:0] BAMS28_HWCFG = 32'h99C0_0021;
    localparam logic [31:0] BAMS29_HWCFG = 32'h99D0_0021;
    localparam logic [31:0] BAMS30_HWCFG = 32'h99E0_0021;
    localparam logic [31:0] BAMS31_HWCFG = 32'h99F0_0021;

    localparam logic [31:0] FEATURE1_RESET = 32'h0000_0801;
    localparam logic [31:0] FEATURE2_RESET = 32'h0010_4082;
    localparam logic [31:0] REVISION_RESET = 32'h0001_0401;

    logic [31:0] bamsn_hwcfg[1:31];
    logic [31:0] bamsn_expected[1:31];
    logic [31:0] bam0_expected, ir_expected;
    logic [31:0] feature1_expected, feature2_expected, revision_expected;
    int pass_count, fail_count, total_count;

    function new(string name = "apb_reg_scoreboard", uvm_component parent = null);
        super.new(name, parent);
        analysis_export = new("analysis_export", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(virtual apb_master_if)::get(this, "", "vif", vif) ||
            vif == null)
            `uvm_fatal("APB_SCB_NOVIF", "Missing APB master vif for reset monitoring")

        bamsn_hwcfg[1] = BAMS1_HWCFG;
        bamsn_hwcfg[2] = BAMS2_HWCFG;
        bamsn_hwcfg[3] = BAMS3_HWCFG;
        bamsn_hwcfg[4] = BAMS4_HWCFG;
        bamsn_hwcfg[5] = BAMS5_HWCFG;
        bamsn_hwcfg[6] = BAMS6_HWCFG;
        bamsn_hwcfg[7] = BAMS7_HWCFG;
        bamsn_hwcfg[8] = BAMS8_HWCFG;
        bamsn_hwcfg[9] = BAMS9_HWCFG;
        bamsn_hwcfg[10] = BAMS10_HWCFG;
        bamsn_hwcfg[11] = BAMS11_HWCFG;
        bamsn_hwcfg[12] = BAMS12_HWCFG;
        bamsn_hwcfg[13] = BAMS13_HWCFG;
        bamsn_hwcfg[14] = BAMS14_HWCFG;
        bamsn_hwcfg[15] = BAMS15_HWCFG;
        bamsn_hwcfg[16] = BAMS16_HWCFG;
        bamsn_hwcfg[17] = BAMS17_HWCFG;
        bamsn_hwcfg[18] = BAMS18_HWCFG;
        bamsn_hwcfg[19] = BAMS19_HWCFG;
        bamsn_hwcfg[20] = BAMS20_HWCFG;
        bamsn_hwcfg[21] = BAMS21_HWCFG;
        bamsn_hwcfg[22] = BAMS22_HWCFG;
        bamsn_hwcfg[23] = BAMS23_HWCFG;
        bamsn_hwcfg[24] = BAMS24_HWCFG;
        bamsn_hwcfg[25] = BAMS25_HWCFG;
        bamsn_hwcfg[26] = BAMS26_HWCFG;
        bamsn_hwcfg[27] = BAMS27_HWCFG;
        bamsn_hwcfg[28] = BAMS28_HWCFG;
        bamsn_hwcfg[29] = BAMS29_HWCFG;
        bamsn_hwcfg[30] = BAMS30_HWCFG;
        bamsn_hwcfg[31] = BAMS31_HWCFG;
        reset_expected_registers();
        pass_count = 0;
        fail_count = 0;
        total_count = 0;
    endfunction

    protected function void reset_expected_registers();
        bam0_expected = BAM0_HWCFG & ~BAM_RESERVED_MASK;
        for (int i = 1; i <= 31; i++)
            bamsn_expected[i] = bamsn_hwcfg[i] & BAMSN_RW_MASK;
        ir_expected       = IR_RESET;
        feature1_expected = FEATURE1_RESET;
        feature2_expected = FEATURE2_RESET;
        revision_expected = REVISION_RESET;
    endfunction

    virtual task run_phase(uvm_phase phase);
        super.run_phase(phase);
        forever begin
            wait (vif.PResetn_reg === 1'b0);
            reset_expected_registers();
            `uvm_info("APB_SCB_RESET", "Reloaded APB register defaults", UVM_LOW)
            wait (vif.PResetn_reg === 1'b1);
        end
    endtask

    function bit is_bamsn_addr(logic [31:0] addr);
        return (addr >= 32'h0000_0004 &&
                addr <= 32'h0000_007C &&
                addr[1:0] == 2'b00);
    endfunction

    function bit is_valid_addr(logic [31:0] addr);
        return (addr == BAM0_ADDR ||
                is_bamsn_addr(addr) ||
                addr == IR_ADDR ||
                addr == FEATURE1_ADDR ||
                addr == FEATURE2_ADDR ||
                addr == REVISION_ADDR);
    endfunction

    function string get_reg_name(logic [31:0] addr);
        if (addr == BAM0_ADDR)          return "BAM0";
        else if (is_bamsn_addr(addr))   return $sformatf("BAMS%0d", addr[6:2]);
        else if (addr == IR_ADDR)       return "IR";
        else if (addr == FEATURE1_ADDR) return "FEATURE1";
        else if (addr == FEATURE2_ADDR) return "FEATURE2";
        else if (addr == REVISION_ADDR) return "REVISION";
        else                          return "UNKNOWN";
    endfunction

    function void update_register(ref logic [31:0] expected,
                                  input logic [31:0] wdata,
                                  input logic [3:0] strb,
                                  input logic [31:0] rw_mask);
        logic [31:0] byte_mask;
        for (int i = 0; i < 4; i++) begin
            if (strb[i]) begin
                byte_mask = 32'hFF << (i * 8);
                byte_mask = byte_mask & rw_mask;
                expected = (expected & ~byte_mask) | (wdata & byte_mask);
            end
        end
    endfunction

    function void update_bam0(apb_master_transaction tr);
        update_register(bam0_expected, tr.wdata, tr.strb, BAM0_RW_MASK);
    endfunction

    function void update_bamsn(apb_master_transaction tr);
        int index;
        index = tr.addr[6:2];
        update_register(bamsn_expected[index], tr.wdata, tr.strb, BAMSN_RW_MASK);
    endfunction

    function void update_ir(apb_master_transaction tr);
        update_register(ir_expected, tr.wdata, tr.strb, IR_RW_MASK);
    endfunction

    function logic [31:0] get_expected(logic [31:0] addr);
        if (addr == BAM0_ADDR)          return bam0_expected;
        else if (is_bamsn_addr(addr))   return bamsn_expected[addr[6:2]];
        else if (addr == IR_ADDR)       return ir_expected;
        else if (addr == FEATURE1_ADDR) return feature1_expected;
        else if (addr == FEATURE2_ADDR) return feature2_expected;
        else if (addr == REVISION_ADDR) return revision_expected;
        else                          return 32'hXXXX_XXXX;
    endfunction

    function void display_transaction(apb_master_transaction tr, string result);
        $display("");
        $display("--------------------------------------------------");
        $display("              APB TRANSACTION INFO                ");
        $display("--------------------------------------------------");
        $display("Simulation Time : %0t", $time);
        $display("Transaction : %0d", total_count);
        $display("Register    : %s", get_reg_name(tr.addr));
        $display("Address     : 0x%08h", tr.addr);
        $display("Operation   : %s", tr.rw ? "WRITE" : "READ");
        $display("Write Data  : 0x%08h", tr.wdata);
        $display("Read Data   : 0x%08h", tr.rdata);
        $display("PSTRB       : %04b", tr.strb);
        $display("PSLVERR     : %0b", tr.slverr);
        $display("Result      : %s", result);
        $display("--------------------------------------------------");
    endfunction

    function void write(apb_master_transaction tr);
        logic [31:0] expected;
        string reg_name;

        total_count++;
        reg_name = get_reg_name(tr.addr);

        if (!is_valid_addr(tr.addr)) begin
            fail_count++;
            display_transaction(tr, "FAIL - INVALID ADDRESS");
            `uvm_error("SCB", $sformatf("Invalid address: 0x%08h", tr.addr))
            return;
        end

        if (tr.slverr) begin
            fail_count++;
            display_transaction(tr, "FAIL - PSLVERR");
            `uvm_error("SCB", $sformatf("PSLVERR asserted at %s, addr=0x%08h",
                      reg_name, tr.addr))
            return;
        end

        if (tr.rw) begin
            if (tr.addr == BAM0_ADDR)          update_bam0(tr);
            else if (is_bamsn_addr(tr.addr))   update_bamsn(tr);
            else if (tr.addr == IR_ADDR)       update_ir(tr);

            pass_count++;
            display_transaction(tr, "PASS - WRITE");
            `uvm_info("SCB", $sformatf("PASS WRITE %s addr=0x%08h wdata=0x%08h",
                          reg_name, tr.addr, tr.wdata), UVM_LOW)
        end
        else begin
            expected = get_expected(tr.addr);

            if (tr.rdata === expected) begin
                pass_count++;
                display_transaction(tr, "PASS - READ");
                `uvm_info("SCB", $sformatf("PASS READ %s addr=0x%08h rdata=0x%08h",
                              reg_name, tr.addr, tr.rdata), UVM_LOW)
            end
            else begin
                fail_count++;
                display_transaction(tr, "FAIL - READ DATA MISMATCH");
                $display("Expected    : 0x%08h", expected);
                $display("Actual      : 0x%08h", tr.rdata);
                `uvm_error("SCB", $sformatf(
                           "FAIL READ %s addr=0x%08h expected=0x%08h actual=0x%08h",
                           reg_name, tr.addr, expected, tr.rdata))
            end
        end
    endfunction

    function void report_phase(uvm_phase phase);
        super.report_phase(phase);

        $display("");
        $display("--------------------------------------------------");
        $display("               APB SCOREBOARD SUMMARY             ");
        $display("--------------------------------------------------");
        $display("Total Transactions : %0d", total_count);
        $display("PASS               : %0d", pass_count);
        $display("FAIL               : %0d", fail_count);
        $display("--------------------------------------------------");

        `uvm_info("SCB", $sformatf("SUMMARY: TOTAL=%0d PASS=%0d FAIL=%0d",
                      total_count, pass_count, fail_count), UVM_NONE)
    endfunction
endclass
