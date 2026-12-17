`timescale 1ns/1ps
//==============================================================================
// qspi_rx_shift.v  --  SHARED: RX SHIFT REGISTER + HOLDING REGISTER
//
// Job: collect received nibbles and hold the finished word.
//      shift_en -> shift left by 4 and take in `nibble_in` at the bottom
//      capture  -> copy the shift register into `data` (the user-visible word)
//
// Two views of the received bits:
//      sr_out : the live shift register (changes on every shift)
//      data   : the held word (changes only on `capture`)
//
// Used by the master (rdata, W=32) and by the slave (command W=8 using sr_out,
// write data W=32 using data).
//
// Debug tip: after 8 shift_en pulses (W=32) sr_out holds the whole word;
//            `data` updates only when capture pulses.
//==============================================================================
module qspi_rx_shift #(
    parameter W = 32                    // total bits (multiple of 4)
)(
    input  wire         clk,
    input  wire         rst_n,
    input  wire         shift_en,
    input  wire [3:0]   nibble_in,
    input  wire         capture,
    output reg  [W-1:0] data,
    output wire [W-1:0] sr_out
);

    reg [W-1:0] sr;

    assign sr_out = sr;

    always @(posedge clk) begin
        if (!rst_n) begin
            sr   <= {W{1'b0}};
            data <= {W{1'b0}};
        end else begin
            if (shift_en) sr   <= {sr[W-5:0], nibble_in};
            if (capture)  data <= sr;
        end
    end

endmodule
