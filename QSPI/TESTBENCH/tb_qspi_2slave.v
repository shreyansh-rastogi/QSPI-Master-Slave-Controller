//==============================================================================
// tb_qspi_2slave.v  --  DETAILED testbench: one master, TWO slaves (for us)
//
// Same three-way scoreboard idea as tb_qspi_mon.v, extended with everything a
// second slave can break:
//   INTENT  what we asked for (which slave, read or write, which word)
//   PINS    what the pin-level monitor decoded (it watches sck, io and the
//           AND of both chip selects, so any frame to either slave is seen)
//   RESULT  what the selected slave reported (write) or master rdata (read)
//
// Checks per frame
//   * exactly one new frame on the pins, correct opcode, 10 / 12 SCK pulses
//   * the CORRECT chip select went low, the other never moved
//   * write: only the selected slave got rx_valid + the word; the other slave's
//     rx_data is unchanged
//   * read : master rdata = the selected slave's word. The other slave holds the
//     bit-inverted word, so any mix-up is visible
// Always-on checks
//   * cs_n is never 2'b00 (both selected)
//   * only the selected slave ever drives io; never two drivers at once; no X
//   * done and rx_valid are one clock wide
// Scenarios
//   directed, corner patterns, back-to-back frames to alternating slaves,
//   slave_sel changed / START pulsed while busy (must be ignored),
//   random mix, reset in the middle of a frame, recovery.
//
// Simulation top for Vivado: tb_qspi_2slave  (add qspi_monitor.v and qspi_master_2s.v)
//==============================================================================
`timescale 1ns/1ps

module tb_qspi_2slave;

    parameter CLK_DIV       = 16;
    parameter N_RANDOM      = 40;           // random frames
    parameter IO_SETUP_CLKS = 2;            // CLK_DIV = 8 leaves only 1 clk: set 1 there
    localparam real CLK_NS  = 10.0;

    reg         clk = 1'b0, rst_n = 1'b0, start = 1'b0, rw = 1'b0, slave_sel = 1'b0, abort_ok = 1'b0;
    reg  [31:0] wdata = 32'd0, tx0 = 32'd0, tx1 = 32'd0;
    wire [31:0] rdata, rx0, rx1;
    wire        busy, done, sck, rv0, rv1;
    wire [1:0]  cs_n;
    wire [3:0]  io;

    always #5 clk = ~clk;                   // 100 MHz

    qspi_master_2s #(.CLK_DIV(CLK_DIV)) dut_m (
        .clk(clk), .rst_n(rst_n),
        .start(start), .rw(rw), .slave_sel(slave_sel), .wdata(wdata),
        .rdata(rdata), .busy(busy), .done(done),
        .sck(sck), .cs_n(cs_n), .io(io)
    );

    qspi_slave dut_s0 (.clk(clk), .rst_n(rst_n), .sck(sck), .cs_n(cs_n[0]), .io(io),
                       .tx_data(tx0), .rx_data(rx0), .rx_valid(rv0));
    qspi_slave dut_s1 (.clk(clk), .rst_n(rst_n), .sck(sck), .cs_n(cs_n[1]), .io(io),
                       .tx_data(tx1), .rx_data(rx1), .rx_valid(rv1));

    // pin-level monitor: a frame to EITHER slave is a frame (cs low when any low)
    wire        cs_any_n = &cs_n;
    wire [31:0] m_frames, m_data, m_errs, m_warns;
    wire [7:0]  m_cmd, m_cycles;
    wire        m_known;

    qspi_monitor #(.SCK_PERIOD_NS(CLK_DIV * CLK_NS), .IO_SETUP_NS(IO_SETUP_CLKS * CLK_NS), .VERBOSE(0)) mon (
        .sck(sck), .cs_n(cs_any_n), .io(io), .abort_ok(abort_ok),
        .frame_count(m_frames), .last_cmd(m_cmd), .last_data(m_data),
        .last_cycles(m_cycles), .last_known(m_known),
        .error_count(m_errs), .warn_count(m_warns)
    );

    //--------------------------------------------------------------------------
    // Result capture
    //--------------------------------------------------------------------------
    integer sb_errors = 0, done_count = 0, rv0_count = 0, rv1_count = 0;
    integer frames_issued = 0, writes0 = 0, writes1 = 0;
    integer wd = 0, w0 = 0, w1 = 0;
    reg [31:0] last_rd = 32'd0, last_rx0 = 32'd0, last_rx1 = 32'd0;
    reg        exp_sel = 1'b0, saw_cs0 = 1'b0, saw_cs1 = 1'b0;

    always @(posedge done) begin done_count = done_count + 1; last_rd  = rdata; end
    always @(posedge rv0)  begin rv0_count  = rv0_count  + 1; last_rx0 = rx0;   end
    always @(posedge rv1)  begin rv1_count  = rv1_count  + 1; last_rx1 = rx1;   end
    always @(negedge cs_n[0]) saw_cs0 = 1'b1;
    always @(negedge cs_n[1]) saw_cs1 = 1'b1;

    task fail(input [8*96-1:0] why);
    begin
        sb_errors = sb_errors + 1;
        $display("[%0t]   SB ERROR: %0s", $time, why);
    end
    endtask

    //--------------------------------------------------------------------------
    // Always-on checks
    //--------------------------------------------------------------------------
    always @(cs_n)
        if (rst_n) begin
            if (cs_n === 2'b00)                fail("both chip selects are low");
            if (cs_n[~exp_sel] === 1'b0)       fail("the NOT-selected chip select went low");
        end

    always @(posedge clk)
        if (rst_n) begin
            if (dut_s0.io_oe && dut_s1.io_oe)                         fail("both slaves driving io");
            if (dut_m.u_master.io_oe && (dut_s0.io_oe || dut_s1.io_oe)) fail("master and a slave driving io (contention)");
            if (dut_s0.io_oe &&  exp_sel)                             fail("slave 0 drove io but slave 1 was selected");
            if (dut_s1.io_oe && !exp_sel)                             fail("slave 1 drove io but slave 0 was selected");
            if ((dut_m.u_master.io_oe || dut_s0.io_oe || dut_s1.io_oe) && ((^io) === 1'bx))
                                                                       fail("X on io while a side is driving");
            wd = done ? wd + 1 : 0;   w0 = rv0 ? w0 + 1 : 0;   w1 = rv1 ? w1 + 1 : 0;
            if (wd > 1) begin fail("done wider than 1 clk");     wd = 0; end
            if (w0 > 1) begin fail("rx_valid 0 wider than 1 clk"); w0 = 0; end
            if (w1 > 1) begin fail("rx_valid 1 wider than 1 clk"); w1 = 0; end
        end

    //--------------------------------------------------------------------------
    // Tasks
    //--------------------------------------------------------------------------
    integer s_mf, s_dn, s_rv0, s_rv1, s_me, s_bad;
    reg [31:0] s_k0, s_k1;

    task snap;                                        // remember the state before a frame
    begin
        s_mf = m_frames;  s_dn = done_count;  s_rv0 = rv0_count;  s_rv1 = rv1_count;
        s_me = m_errs;    s_bad = sb_errors;  s_k0 = last_rx0;    s_k1 = last_rx1;
        saw_cs0 = 1'b0;   saw_cs1 = 1'b0;
    end
    endtask

    task pulse_start(input sel, input r, input [31:0] d);
    begin
        @(posedge clk);
        slave_sel <= sel;  rw <= r;  wdata <= d;  start <= 1'b1;
        @(posedge clk);
        start <= 1'b0;
    end
    endtask

    // the three-way comparison, for the frame that just finished
    task check_frame(input sel, input r, input [31:0] d);
    begin
        if (m_frames !== s_mf + 1)             fail("monitor did not decode exactly one new frame");
        if (m_cmd    !== (r ? 8'h03 : 8'h02))  fail("command on the pins does not match the request");
        if (m_cycles !== (r ? 8'd12 : 8'd10))  fail("wrong number of SCK pulses on the pins");
        if (m_data   !== d)                    fail("INTENT vs PINS: data on the pins differs from the request");
        if (done_count !== s_dn + 1)           fail("done did not pulse exactly once");
        if (saw_cs0 !== !sel || saw_cs1 !== sel) fail("the wrong chip select went low");
        if (r) begin
            if (last_rd !== d)                 fail("PINS vs RESULT: master rdata differs (wrong slave answered?)");
            if (rv0_count !== s_rv0 || rv1_count !== s_rv1) fail("a slave pulsed rx_valid during a read");
        end else if (sel) begin
            if (rv1_count !== s_rv1 + 1)       fail("slave 1 rx_valid did not pulse exactly once");
            if (last_rx1  !== d)               fail("PINS vs RESULT: slave 1 rx_data differs");
            if (rv0_count !== s_rv0)           fail("slave 0 reacted to a frame for slave 1");
            if (last_rx0  !== s_k0)            fail("slave 0 data changed during a frame for slave 1");
        end else begin
            if (rv0_count !== s_rv0 + 1)       fail("slave 0 rx_valid did not pulse exactly once");
            if (last_rx0  !== d)               fail("PINS vs RESULT: slave 0 rx_data differs");
            if (rv1_count !== s_rv1)           fail("slave 1 reacted to a frame for slave 0");
            if (last_rx1  !== s_k1)            fail("slave 1 data changed during a frame for slave 0");
        end
        if (m_errs !== s_me)                   fail("monitor reported a protocol violation in this frame");

        if (sb_errors == s_bad)
            $display("[%0t] PASS  S%0d %0s 0x%08h   pins=0x%08h  result=0x%08h  cs_n went low: %0s",
                     $time, sel, r ? "READ " : "WRITE", d, m_data,
                     r ? last_rd : (sel ? last_rx1 : last_rx0), sel ? "CS1" : "CS0");
        else
            $display("[%0t] FAIL  S%0d %0s 0x%08h   pins=0x%08h", $time, sel, r ? "READ " : "WRITE", d, m_data);
    end
    endtask

    // one complete frame to slave `sel`. For a read, `d` is the word that slave
    // holds; the OTHER slave holds ~d so a mix-up cannot go unnoticed.
    task run_frame(input sel, input r, input [31:0] d);
    begin
        snap;
        exp_sel = sel;
        if (r) begin
            if (sel) begin tx1 = d; tx0 = ~d; end
            else     begin tx0 = d; tx1 = ~d; end
        end
        frames_issued = frames_issued + 1;
        if (!r) begin if (sel) writes1 = writes1 + 1; else writes0 = writes0 + 1; end
        pulse_start(sel, r, d);
        @(posedge done);
        wait (!busy);
        check_frame(sel, r, d);
    end
    endtask

    // while a frame runs: change slave_sel (no start) and pulse START at the other
    // slave. Both must be ignored; the frame must finish for the ORIGINAL slave.
    task busy_disturb_test(input sel, input r, input [31:0] d);
    begin
        snap;
        exp_sel = sel;
        if (r) begin
            if (sel) begin tx1 = d; tx0 = ~d; end
            else     begin tx0 = d; tx1 = ~d; end
        end
        frames_issued = frames_issued + 1;
        if (!r) begin if (sel) writes1 = writes1 + 1; else writes0 = writes0 + 1; end
        pulse_start(sel, r, d);
        repeat (40) @(posedge clk);                 // frame is running
        slave_sel <= ~sel;                          // 1) selection changes with no start
        repeat (20) @(posedge clk);
        pulse_start(~sel, ~r, ~d);                  // 2) START for the other slave, other direction
        @(posedge done);
        wait (!busy);
        check_frame(sel, r, d);
    end
    endtask

    // reset in the middle of a read from slave 1, then prove the system recovers
    task reset_mid_frame;
        integer bad0, r0, r1;
    begin
        bad0 = sb_errors;  r0 = rv0_count;  r1 = rv1_count;
        abort_ok = 1'b1;
        exp_sel = 1'b1;
        tx1 = 32'h13572468;  tx0 = ~32'h13572468;
        pulse_start(1'b1, 1'b1, 32'h13572468);
        repeat (CLK_DIV * 8) @(posedge clk);        // roughly in the data phase
        rst_n <= 1'b0;  repeat (2) @(posedge clk);
        if (cs_n !== 2'b11)      fail("chip selects not released while still in reset");
        if (busy !== 1'b0)       fail("busy not cleared while still in reset");
        @(posedge clk);  rst_n <= 1'b1;
        repeat (60) @(posedge clk);                 // longer than the CS_N-high gap rule
        abort_ok = 1'b0;
        if (busy !== 1'b0)       fail("busy still high after reset");
        if (cs_n !== 2'b11)      fail("chip selects not both high after reset");
        if (io !== 4'bzzzz)      fail("bus not released after reset");
        if (rv0_count !== r0 || rv1_count !== r1) fail("rx_valid pulsed because of the reset");
        if (sb_errors == bad0) $display("[%0t] PASS  reset in the middle of a frame: both chip selects high, bus released, idle", $time);
    end
    endtask

    //--------------------------------------------------------------------------
    // Test sequence
    //--------------------------------------------------------------------------
    integer i, seed = 11;
    reg [31:0] v;

    initial begin
        $display("==== QSPI 2-slave test (CLK_DIV = %0d) ====", CLK_DIV);
        repeat (4) @(posedge clk);  rst_n <= 1'b1;  repeat (4) @(posedge clk);

        $display("--- directed: one write and one read per slave");
        run_frame(1'b0, 1'b0, 32'hA5C31E77);
        run_frame(1'b1, 1'b0, 32'h12345678);
        run_frame(1'b0, 1'b1, 32'hDEADBEEF);
        run_frame(1'b1, 1'b1, 32'hCAFEF00D);

        $display("--- corner patterns on both slaves");
        run_frame(1'b0, 1'b0, 32'h00000000);  run_frame(1'b1, 1'b0, 32'h00000000);
        run_frame(1'b0, 1'b0, 32'hFFFFFFFF);  run_frame(1'b1, 1'b0, 32'hFFFFFFFF);
        run_frame(1'b0, 1'b0, 32'h80000001);  run_frame(1'b1, 1'b0, 32'h80000001);
        run_frame(1'b0, 1'b1, 32'h00000000);  run_frame(1'b1, 1'b1, 32'h00000000);
        run_frame(1'b0, 1'b1, 32'hFFFFFFFF);  run_frame(1'b1, 1'b1, 32'hFFFFFFFF);
        run_frame(1'b0, 1'b1, 32'h80000001);  run_frame(1'b1, 1'b1, 32'h80000001);

        $display("--- back-to-back frames, alternating slaves, no idle time");
        run_frame(1'b0, 1'b0, 32'h0000A001);
        run_frame(1'b1, 1'b0, 32'h0000B002);
        run_frame(1'b0, 1'b1, 32'h0000C003);
        run_frame(1'b1, 1'b1, 32'h0000D004);
        run_frame(1'b1, 1'b1, 32'h0000E005);
        run_frame(1'b0, 1'b0, 32'h0000F006);

        $display("--- slave_sel changed / START pulsed while busy (must be ignored)");
        busy_disturb_test(1'b0, 1'b0, 32'h0BAD0BAD);
        busy_disturb_test(1'b1, 1'b1, 32'h600D600D);
        busy_disturb_test(1'b1, 1'b0, 32'hC0FFEE11);
        busy_disturb_test(1'b0, 1'b1, 32'hFEEDFACE);

        $display("--- random mix of slave, direction and data");
        for (i = 0; i < N_RANDOM; i = i + 1) begin
            v = $random(seed);
            run_frame($random(seed), $random(seed), v);
        end

        $display("--- reset in the middle of a frame, then recovery");
        reset_mid_frame;
        run_frame(1'b1, 1'b1, 32'h2468ACE0);
        run_frame(1'b0, 1'b1, 32'h13579BDF);
        run_frame(1'b0, 1'b0, 32'h0246813B);
        run_frame(1'b1, 1'b0, 32'h1357924A);

        // totals
        if (done_count !== frames_issued) begin
            sb_errors = sb_errors + 1;
            $display("SB ERROR: done pulses %0d, frames issued %0d", done_count, frames_issued);
        end
        if (rv0_count !== writes0 || rv1_count !== writes1) begin
            sb_errors = sb_errors + 1;
            $display("SB ERROR: rx_valid pulses s0=%0d s1=%0d, writes issued s0=%0d s1=%0d",
                     rv0_count, rv1_count, writes0, writes1);
        end

        $display("==== summary: %0d frames (slave 0: %0d writes, slave 1: %0d writes), monitor decoded %0d, monitor errors %0d, warnings %0d, scoreboard errors %0d ====",
                 frames_issued, writes0, writes1, m_frames, m_errs, m_warns, sb_errors);
        if (sb_errors == 0 && m_errs == 0) $display("ALL TESTS PASSED");
        else                               $display("TESTS FAILED");
        $finish;
    end

    initial begin                                   // watchdog
        #100_000_000;
        $display("TIMEOUT: simulation did not finish");
        $finish;
    end

endmodule
