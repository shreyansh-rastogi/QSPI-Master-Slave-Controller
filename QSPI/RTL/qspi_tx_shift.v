`timescale 1ns/1ps
//==============================================================================
// qspi_tx_shift.v  --  block 3 of 6: TX SHIFT REGISTER
//
// Job: hold the bits to send and present them 4 at a time, MSB first.
//      load      -> copy load_data in (takes priority over shift)
//      shift_en  -> move to the next nibble (shift left by 4)
//      nibble_out is always the top 4 bits.
//
// The master loads {opcode[7:0], wdata[31:0]} (W = 40), so the opcode goes out
// first, then wdata[31:28], wdata[27:24] ... wdata[3:0].
//
// Debug tip: after load, nibble_out = opcode[7:4]. After 1 shift = opcode[3:0].
//            After 2 shifts = wdata[31:28].
//==============================================================================
module qspi_tx_shift #(
    parameter W = 40                    // total bits (multiple of 4)
)(
    input  wire         clk,
    input  wire         rst_n,
    input  wire         load,
    input  wire [W-1:0] load_data,
    input  wire         shift_en,
    output wire [3:0]   nibble_out
);

    reg [W-1:0] sr;

    always @(posedge clk) begin
        if (!rst_n)        sr <= {W{1'b0}};
        else if (load)     sr <= load_data;
        else if (shift_en) sr <= {sr[W-5:0], 4'b0000};
    end

    assign nibble_out = sr[W-1 -: 4];

endmodule
