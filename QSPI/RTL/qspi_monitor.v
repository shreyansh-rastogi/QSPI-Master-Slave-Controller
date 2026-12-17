//==============================================================================
// qspi_monitor.v  --  PASSIVE PIN-LEVEL MONITOR (independent of the RTL)
//
// It sees only the three QSPI pins: sck, cs_n, io[3:0]. It never looks inside
// the master or the slave. From the pins alone it
//   1. decodes every frame (command, data word, number of SCK pulses), and
//   2. checks the protocol and timing rules of our frozen spec.
// Write it once, point it at any master/slave pair (or at a real chip).
//
// Rules checked (the code appears in every error message):
//   E01_SCK_WHILE_CS_HIGH          SCK must not toggle while CS_N is high
//   E02_CS_SETUP                   CS_N low >= SETUP_PERIODS before 1st SCK rise
//   E03_CS_GAP                     CS_N high >= GAP_PERIODS between frames
//   E04_CS_HOLD                    CS_N stays low >= HOLD_PERIODS after last SCK fall
//   E05_FRAME_LENGTH               write = 10 SCK pulses, read = 12
//   E06_DUMMY_DRIVEN               read: the 2 dummy cycles must be undriven (all z)
//   E07_X_OR_Z_IN_COMMAND / _DATA  driven phases must carry clean 0/1 values
//   E08_SCK_NOT_IDLE_LOW           SCK must be low when CS_N falls and rises
//   E09_SCK_PERIOD / E09_SCK_DUTY  SCK period = SCK_PERIOD_NS, 50 % duty
//   E10_IO_SETUP                   IO stable >= IO_SETUP_NS before each SCK rise
//   E11_IO_CHANGE_WHILE_SCK_HIGH   IO changes only while SCK is low (mode 0)
//   E12_IO_NOT_Z_WHILE_CS_HIGH     bus must be released within Z_GUARD_NS of CS_N rising
//   E14_CS_PULSE_NO_CLOCKS         a CS_N pulse with no SCK pulses
//   E15_DRIVEN_AFTER_UNKNOWN_OPCODE  nobody may drive after an unknown opcode
//
// abort_ok = 1 turns the "frame shape" errors (E04 E05 E08 E09 E10 E11) into
// warnings. Use it only around a deliberate abort / reset in the middle of a frame.
//==============================================================================
`timescale 1ns/1ps

module qspi_monitor #(
    parameter real SCK_PERIOD_NS = 160.0,   // expected SCK period (CLK_DIV * clk period)
    parameter real SETUP_PERIODS = 2.0,     // CS_N low before first SCK rise
    parameter real GAP_PERIODS   = 2.0,     // CS_N high between frames
    parameter real HOLD_PERIODS  = 1.0,     // CS_N low after last SCK fall
    parameter real IO_SETUP_NS   = 20.0,    // IO stable before SCK rise
    parameter real Z_GUARD_NS    = 50.0,    // bus must be Z within this time of CS_N rising
                                            // (our slave needs ~3 clk: its synchronizer delay)
    parameter real TOL_NS        = 1.0,     // timing tolerance
    parameter      VERBOSE       = 0        // 1 = print a line per decoded frame
)(
    input  wire        sck,
    input  wire        cs_n,
    input  wire [3:0]  io,
    input  wire        abort_ok,

    output reg  [31:0] frame_count,         // frames decoded so far
    output reg  [7:0]  last_cmd,            // last frame: command byte
    output reg  [31:0] last_data,           // last frame: 32-bit data word
    output reg  [7:0]  last_cycles,         // last frame: SCK pulses seen
    output reg         last_known,          // last frame: opcode was 0x02 or 0x03
    output reg  [31:0] error_count,
    output reg  [31:0] warn_count
);

    reg  [3:0] nib [0:15];                  // nibble sampled at SCK rise number n (1..15)
    integer    ncyc;                        // SCK rising edges in the current frame
    integer    i, first, exp_len;
    real       t_cs_fall, t_cs_rise, t_rise, t_fall, t_io_chg, d;
    reg        frame_active, cs_seen, have_prev;
    reg        bad_bits, known;
    reg [7:0]  cmd;
    reg [31:0] dat;

    initial begin
        frame_count = 0;  error_count = 0;  warn_count = 0;
        last_cmd = 0;  last_data = 0;  last_cycles = 0;  last_known = 0;
        ncyc = 0;  frame_active = 0;  cs_seen = 0;  have_prev = 0;
        t_cs_fall = 0;  t_cs_rise = 0;  t_rise = 0;  t_fall = 0;  t_io_chg = 0;
    end

    // hard error: never downgraded
    task err(input [8*48-1:0] code);
    begin
        error_count = error_count + 1;
        $display("[%0t] MONITOR ERROR %0s (frame %0d, SCK pulse %0d)",
                 $time, code, frame_count + 1, ncyc);
    end
    endtask

    // frame-shape error: becomes a warning while abort_ok = 1
    task err_shape(input [8*48-1:0] code);
    begin
        if (abort_ok) begin
            warn_count = warn_count + 1;
            $display("[%0t] MONITOR WARN  %0s (abort_ok)", $time, code);
        end else
            err(code);
    end
    endtask

    //--------------------------------------------------------------------------
    // CS_N falls: a frame starts
    //--------------------------------------------------------------------------
    always @(negedge cs_n) begin
        if (cs_seen) begin
            frame_active = 1;
            ncyc         = 0;
            t_cs_fall    = $realtime;
            if (sck !== 1'b0) err_shape("E08_SCK_NOT_IDLE_LOW");
            if (have_prev && ($realtime - t_cs_rise) < GAP_PERIODS * SCK_PERIOD_NS - TOL_NS)
                err("E03_CS_GAP");
        end
    end

    //--------------------------------------------------------------------------
    // SCK rises: sample IO, check setup of CS_N and of IO, check the period
    //--------------------------------------------------------------------------
    always @(posedge sck) begin
        if (cs_seen && cs_n === 1'b1) begin
            err("E01_SCK_WHILE_CS_HIGH");
        end else if (frame_active) begin
            ncyc = ncyc + 1;
            if (ncyc == 1) begin
                if (($realtime - t_cs_fall) < SETUP_PERIODS * SCK_PERIOD_NS - TOL_NS)
                    err("E02_CS_SETUP");
            end else begin
                d = ($realtime - t_rise) - SCK_PERIOD_NS;
                if (d > TOL_NS || d < -TOL_NS) err_shape("E09_SCK_PERIOD");
            end
            if (ncyc <= 15) nib[ncyc] = io;
            if (($realtime - t_io_chg) < IO_SETUP_NS) err_shape("E10_IO_SETUP");
            t_rise = $realtime;
        end
    end

    //--------------------------------------------------------------------------
    // SCK falls: check the duty cycle
    //--------------------------------------------------------------------------
    always @(negedge sck) begin
        if (cs_seen && cs_n === 1'b1) begin
            err("E01_SCK_WHILE_CS_HIGH");
        end else if (frame_active) begin
            if (ncyc > 0) begin
                d = ($realtime - t_rise) - SCK_PERIOD_NS / 2.0;
                if (d > TOL_NS || d < -TOL_NS) err_shape("E09_SCK_DUTY");
            end
            t_fall = $realtime;
        end
    end

    //--------------------------------------------------------------------------
    // IO changes: record the time; in mode 0 it may only change while SCK is low
    //--------------------------------------------------------------------------
    always @(io) begin
        t_io_chg = $realtime;
        if (frame_active && sck === 1'b1) err_shape("E11_IO_CHANGE_WHILE_SCK_HIGH");
    end

    //--------------------------------------------------------------------------
    // CS_N rises: the frame is over. Check, decode, publish.
    //--------------------------------------------------------------------------
    always @(posedge cs_n) begin
        if (frame_active) begin
            frame_active = 0;
            have_prev    = 1;
            t_cs_rise    = $realtime;
            if (sck !== 1'b0) err_shape("E08_SCK_NOT_IDLE_LOW");

            if (ncyc == 0) begin
                err("E14_CS_PULSE_NO_CLOCKS");
            end else begin
                if (($realtime - t_fall) < HOLD_PERIODS * SCK_PERIOD_NS - TOL_NS)
                    err_shape("E04_CS_HOLD");

                // command = SCK pulses 1 and 2
                bad_bits = (ncyc < 2) ? 1'b1 : ((^{nib[1], nib[2]}) === 1'bx);
                cmd      = {nib[1], nib[2]};
                known    = !bad_bits && (cmd == 8'h02 || cmd == 8'h03);
                dat      = 32'd0;
                if (bad_bits && ncyc >= 2) err("E07_X_OR_Z_IN_COMMAND");

                if (known) begin
                    exp_len = (cmd == 8'h02) ? 10 : 12;
                    first   = (cmd == 8'h02) ?  3 :  5;
                    if (ncyc != exp_len) err_shape("E05_FRAME_LENGTH");
                    if (cmd == 8'h03)                       // read: dummy cycles 3 and 4
                        for (i = 3; i <= 4; i = i + 1)
                            if (i <= ncyc && nib[i] !== 4'bzzzz) err("E06_DUMMY_DRIVEN");
                    for (i = first; i < first + 8; i = i + 1)
                        if (i <= ncyc) begin
                            if ((^nib[i]) === 1'bx) err("E07_X_OR_Z_IN_DATA");
                            dat = {dat[27:0], nib[i]};
                        end
                end else if (!bad_bits) begin
                    warn_count = warn_count + 1;
                    $display("[%0t] MONITOR WARN  unknown opcode 0x%02h", $time, cmd);
                    for (i = 3; i <= ncyc && i <= 15; i = i + 1)
                        if (nib[i] !== 4'bzzzz) err("E15_DRIVEN_AFTER_UNKNOWN_OPCODE");
                end

                frame_count = frame_count + 1;
                last_cmd    = cmd;
                last_data   = dat;
                last_cycles = ncyc;
                last_known  = known;
                if (VERBOSE)
                    $display("[%0t] MONITOR frame %0d: %0s cmd=0x%02h data=0x%08h pulses=%0d",
                             $time, frame_count,
                             (cmd == 8'h02) ? "WRITE" : (cmd == 8'h03) ? "READ " : "UNKNOWN",
                             cmd, dat, ncyc);
            end
        end
        cs_seen = 1;
    end

    //--------------------------------------------------------------------------
    // After CS_N rises the bus must be released (Z)
    //--------------------------------------------------------------------------
    always @(posedge cs_n) begin
        #(Z_GUARD_NS);
        if (cs_seen && cs_n === 1'b1 && io !== 4'bzzzz) err("E12_IO_NOT_Z_WHILE_CS_HIGH");
    end

endmodule
