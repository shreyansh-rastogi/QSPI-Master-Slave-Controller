//==============================================================================
// tb_qspi_2slave_demo.v  --  SIMPLE testbench for the reviewer
//
// One master, two slaves, five easy-to-read steps. Each step prints what it is
// doing, which chip select went low, what was expected and what happened.
//
//   STEP 1  write 0xA5C31E77 to SLAVE 0      -> slave 0 receives it, slave 1 untouched
//   STEP 2  write 0x12345678 to SLAVE 1      -> slave 1 receives it, slave 0 untouched
//   STEP 3  read from SLAVE 0                -> master gets 0xDEADBEEF (slave 0's word)
//   STEP 4  read from SLAVE 1                -> master gets 0xCAFEF00D (slave 1's word)
//   STEP 5  write to SLAVE 1, then read from SLAVE 0 with no idle time in between
//
// Waveform: only these signals are worth showing (everything else can be removed):
//   clk  start  slave_sel  rw  wdata  cs_n[1:0]  sck  io[3:0]  busy  done  rdata
//   slave0_rx_data  slave0_rx_valid  slave1_rx_data  slave1_rx_valid
// Reading the picture:  cs_n = 10 means slave 0 is selected, 01 means slave 1,
// 11 means idle. io shows Z when nobody drives the bus.
//
// Simulation top for Vivado: tb_qspi_2slave_demo   (needs qspi_master_2s.v)
//==============================================================================
`timescale 1ns/1ps

module tb_qspi_2slave_demo;

    parameter CLK_DIV = 16;                         // SCK = 100 MHz / 16 = 6.25 MHz

    // ---- signals shown in the waveform --------------------------------------
    reg         clk = 1'b0;
    reg         rst_n = 1'b0;
    reg         start = 1'b0;
    reg         rw = 1'b0;                          // 0 = write, 1 = read
    reg         slave_sel = 1'b0;                   // 0 = slave 0, 1 = slave 1
    reg  [31:0] wdata = 32'd0;
    wire [31:0] rdata;
    wire        busy, done, sck;
    wire [1:0]  cs_n;
    wire [3:0]  io;

    // the words each slave returns when it is read
    reg  [31:0] slave0_tx_data = 32'hDEADBEEF;
    reg  [31:0] slave1_tx_data = 32'hCAFEF00D;
    wire [31:0] slave0_rx_data, slave1_rx_data;
    wire        slave0_rx_valid, slave1_rx_valid;

    always #5 clk = ~clk;                           // 100 MHz

    qspi_master_2s #(.CLK_DIV(CLK_DIV)) master (
        .clk(clk), .rst_n(rst_n),
        .start(start), .rw(rw), .slave_sel(slave_sel), .wdata(wdata),
        .rdata(rdata), .busy(busy), .done(done),
        .sck(sck), .cs_n(cs_n), .io(io)
    );

    qspi_slave slave0 (
        .clk(clk), .rst_n(rst_n), .sck(sck), .cs_n(cs_n[0]), .io(io),
        .tx_data(slave0_tx_data), .rx_data(slave0_rx_data), .rx_valid(slave0_rx_valid)
    );

    qspi_slave slave1 (
        .clk(clk), .rst_n(rst_n), .sck(sck), .cs_n(cs_n[1]), .io(io),
        .tx_data(slave1_tx_data), .rx_data(slave1_rx_data), .rx_valid(slave1_rx_valid)
    );

    // ---- small bookkeeping (not for the waveform) ----------------------------
    integer errors = 0;
    integer valid0 = 0, valid1 = 0;                 // rx_valid pulses seen per slave
    always @(posedge slave0_rx_valid) valid0 = valid0 + 1;
    always @(posedge slave1_rx_valid) valid1 = valid1 + 1;

    // ---- one transfer: start it, note which chip select went low, wait ------
    task transfer(input sel, input r, input [31:0] d);
        reg [1:0] seen;
    begin
        @(posedge clk);
        slave_sel <= sel;  rw <= r;  wdata <= d;  start <= 1'b1;
        @(posedge clk);
        start <= 1'b0;
        wait (cs_n !== 2'b11);
        seen = cs_n;
        $display("   chip select seen low: cs_n = %b  (%0s)", seen,
                 (seen == 2'b10) ? "slave 0 selected" : (seen == 2'b01) ? "slave 1 selected" : "ERROR");
        if (seen !== (sel ? 2'b01 : 2'b10)) begin
            errors = errors + 1;
            $display("   FAIL: wrong chip select");
        end
        @(posedge done);
        wait (!busy);
    end
    endtask

    task expect32(input [8*40-1:0] what, input [31:0] got, input [31:0] want);
    begin
        if (got === want)
            $display("   PASS: %0s = 0x%08h", what, got);
        else begin
            errors = errors + 1;
            $display("   FAIL: %0s = 0x%08h, expected 0x%08h", what, got, want);
        end
    end
    endtask

    // ---- the demonstration ---------------------------------------------------
    initial begin : demo
        reg [31:0] s0_before, s1_before;
        integer v0, v1;

        $display("==== QSPI master with TWO slaves ====");
        $display("clock 100 MHz, SCK = clk/%0d = %0.2f MHz, one 32-bit word per frame", CLK_DIV, 100.0 / CLK_DIV);
        repeat (4) @(posedge clk);  rst_n <= 1'b1;  repeat (4) @(posedge clk);

        $display("");
        $display("STEP 1: write 0xA5C31E77 to SLAVE 0");
        s1_before = slave1_rx_data;  v0 = valid0;  v1 = valid1;
        transfer(1'b0, 1'b0, 32'hA5C31E77);
        expect32("slave 0 received", slave0_rx_data, 32'hA5C31E77);
        if (valid0 !== v0 + 1 || valid1 !== v1) begin errors = errors + 1; $display("   FAIL: rx_valid pattern wrong"); end
        else $display("   PASS: only slave 0 reported new data");
        expect32("slave 1 unchanged", slave1_rx_data, s1_before);

        $display("");
        $display("STEP 2: write 0x12345678 to SLAVE 1");
        s0_before = slave0_rx_data;  v0 = valid0;  v1 = valid1;
        transfer(1'b1, 1'b0, 32'h12345678);
        expect32("slave 1 received", slave1_rx_data, 32'h12345678);
        if (valid1 !== v1 + 1 || valid0 !== v0) begin errors = errors + 1; $display("   FAIL: rx_valid pattern wrong"); end
        else $display("   PASS: only slave 1 reported new data");
        expect32("slave 0 unchanged", slave0_rx_data, s0_before);

        $display("");
        $display("STEP 3: read from SLAVE 0 (it holds 0xDEADBEEF)");
        transfer(1'b0, 1'b1, 32'h0);
        expect32("master read", rdata, 32'hDEADBEEF);

        $display("");
        $display("STEP 4: read from SLAVE 1 (it holds 0xCAFEF00D)");
        transfer(1'b1, 1'b1, 32'h0);
        expect32("master read", rdata, 32'hCAFEF00D);

        $display("");
        $display("STEP 5: back-to-back: write 0x0F0F0F0F to SLAVE 1, then read SLAVE 0 straight away");
        transfer(1'b1, 1'b0, 32'h0F0F0F0F);
        expect32("slave 1 received", slave1_rx_data, 32'h0F0F0F0F);
        transfer(1'b0, 1'b1, 32'h0);
        expect32("master read from slave 0", rdata, 32'hDEADBEEF);
        expect32("slave 0 still holds its earlier write", slave0_rx_data, 32'hA5C31E77);

        $display("");
        if (errors == 0) $display("ALL TESTS PASSED  (both slaves work independently, one chip select at a time)");
        else             $display("TESTS FAILED: %0d error(s)", errors);
        $finish;
    end

    initial begin #20_000_000; $display("TIMEOUT"); $finish; end   // watchdog

endmodule
