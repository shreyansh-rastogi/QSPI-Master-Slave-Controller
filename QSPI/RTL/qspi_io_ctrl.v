`timescale 1ns/1ps
//==============================================================================
// qspi_io_ctrl.v  --  block 5 of 6: IO CONTROL (tri-state)
//
// Job: connect this chip to the 4 shared IO wires.
//      oe = 1 -> drive `nibble_out` onto the wires
//      oe = 0 -> release the wires (high impedance, 'z')
//      nibble_in always shows what the wires currently carry.
//
// Debug tip: in a waveform, IO shows 'z' whenever oe = 0 and the slave is not
//            driving. An 'x' means two drivers are fighting (contention).
//==============================================================================
module qspi_io_ctrl (
    input  wire       oe,
    input  wire [3:0] nibble_out,
    output wire [3:0] nibble_in,
    inout  wire [3:0] io
);

    assign io        = oe ? nibble_out : 4'bzzzz;
    assign nibble_in = io;

endmodule
