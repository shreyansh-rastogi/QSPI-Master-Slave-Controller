//==============================================================================
// tb_qspi.v  --  self-checking testbench for qspi_master + qspi_slave
//
// Connects the master and slave through sck, cs_n and io[3:0], then:
//   1. one directed WRITE and one directed READ (easy to read in the waveform)
//   2. corner patterns (all 0, all 1, walking edges)
//   3. random WRITE and READ frames
// It checks every received word, watches for IO contention / X, and prints
// PASS or FAIL at the end.
//
// Change CLK_DIV to test other SCK speeds (even, 8 or more recommended).
//==============================================================================
`timescale 1ns/1ps

module tb_qspi;

    parameter CLK_DIV  = 16;
    parameter N_RANDOM = 20;            // random frames of each kind

    reg         clk   = 1'b0;
    reg         rst_n = 1'b0;
    reg         start = 1'b0;
    reg         rw    = 1'b0;
    reg  [31:0] wdata   = 32'd0;
    reg  [31:0] tx_data = 32'd0;        // word the slave returns on a read

    wire [31:0] rdata;
    wire [31:0] rx_data;
    wire        busy, done, sck, cs_n, rx_valid;
    wire [3:0]  io;

    always #5 clk = ~clk;               // 100 MHz

    //--------------------------------------------------------------------------
    // Design under test
    //--------------------------------------------------------------------------
    qspi_master #(.CLK_DIV(CLK_DIV)) dut_m (
        .clk(clk), .rst_n(rst_n),
        .start(start), .rw(rw), .wdata(wdata),
        .rdata(rdata), .busy(busy), .done(done),
        .sck(sck), .cs_n(cs_n), .io(io)
    );

    qspi_slave dut_s (
        .clk(clk), .rst_n(rst_n),
        .sck(sck), .cs_n(cs_n), .io(io),
        .tx_data(tx_data), .rx_data(rx_data), .rx_valid(rx_valid)
    );

    //--------------------------------------------------------------------------
    // Always-on checkers
    //--------------------------------------------------------------------------
    integer errors   = 0;
    integer n_valid  = 0;               // rx_valid pulses seen
    reg     got_valid = 1'b0;

    // Both sides must never drive IO at the same time
    always @(posedge clk)
        if (rst_n && dut_m.io_oe && dut_s.io_oe) begin
            errors = errors + 1;
            $display("[%0t] ERROR: IO contention (master and slave both driving)", $time);
        end

    // Whoever is driving IO must drive real 0/1 values, never X
    always @(posedge clk)
        if (rst_n && (dut_m.io_oe || dut_s.io_oe) && ((^io) === 1'bx)) begin
            errors = errors + 1;
            $display("[%0t] ERROR: X on IO while a side is driving", $time);
        end

    always @(posedge rx_valid) begin
        n_valid   = n_valid + 1;
        got_valid = 1'b1;
    end

    //--------------------------------------------------------------------------
    // Tasks: one complete frame each. They return when the master is idle again.
    //--------------------------------------------------------------------------
    task do_write(input [31:0] d);
    begin
        got_valid = 1'b0;
        @(posedge clk);
        wdata <= d;  rw <= 1'b0;  start <= 1'b1;
        @(posedge clk);
        start <= 1'b0;
        @(posedge done);
        wait (!busy);
        repeat (4) @(posedge clk);
        if (!got_valid || rx_data !== d) begin
            errors = errors + 1;
            $display("[%0t] FAIL  WRITE 0x%08h  slave got 0x%08h (valid=%b)",
                     $time, d, rx_data, got_valid);
        end else
            $display("[%0t] PASS  WRITE 0x%08h  slave got 0x%08h", $time, d, rx_data);
    end
    endtask

    task do_read(input [31:0] d);
    begin
        tx_data = d;                    // slave will return this word
        @(posedge clk);
        rw <= 1'b1;  start <= 1'b1;
        @(posedge clk);
        start <= 1'b0;
        @(posedge done);
        wait (!busy);
        repeat (4) @(posedge clk);
        if (rdata !== d) begin
            errors = errors + 1;
            $display("[%0t] FAIL  READ  0x%08h  master got 0x%08h", $time, d, rdata);
        end else
            $display("[%0t] PASS  READ  0x%08h  master got 0x%08h", $time, d, rdata);
    end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i;
    integer seed = 1;
    reg [31:0] v;

    initial begin
        $display("==== QSPI test start (CLK_DIV = %0d) ====", CLK_DIV);

        repeat (4) @(posedge clk);
        rst_n <= 1'b1;
        repeat (4) @(posedge clk);

        // 1. directed frames (look at these in the waveform first)
        do_write(32'hA5C31E77);
        do_read (32'hDEADBEEF);

        // 2. corner patterns
        do_write(32'h00000000);
        do_write(32'hFFFFFFFF);
        do_write(32'h80000001);
        do_read (32'h00000000);
        do_read (32'hFFFFFFFF);
        do_read (32'h80000001);

        // 3. random frames
        for (i = 0; i < N_RANDOM; i = i + 1) begin
            v = $random(seed);  do_write(v);
            v = $random(seed);  do_read (v);
        end

        // rx_valid must pulse exactly once per write frame: 1 directed + 3 corner + N_RANDOM
        if (n_valid !== (1 + 3 + N_RANDOM)) begin
            errors = errors + 1;
            $display("ERROR: rx_valid pulses = %0d, expected %0d", n_valid, 1 + 3 + N_RANDOM);
        end

        $display("==== QSPI test done ====");
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("TESTS FAILED: %0d error(s)", errors);
        $finish;
    end

    // Watchdog: stop if the design ever hangs
    initial begin
        #20_000_000;
        $display("TIMEOUT: simulation did not finish");
        $finish;
    end

endmodule
