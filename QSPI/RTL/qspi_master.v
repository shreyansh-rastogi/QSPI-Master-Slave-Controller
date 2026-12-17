`timescale 1ns/1ps
//==============================================================================
// qspi_master.v  --  block 6 of 6: TOP LEVEL (wiring only, no logic)
//
//   start/rw/wdata ->  qspi_master_ctrl  --strobes-->  qspi_tx_shift
//                          |   ^                       qspi_rx_shift
//                          |   |tick                   qspi_io_ctrl
//                          v   |
//                      qspi_tick_gen
//
// Frames (SPI mode 0, 4 bits per SCK cycle):
//   WRITE (0x02): CMD 2 cycles + DATA 8 cycles                  = 10 cycles
//   READ  (0x03): CMD 2 cycles + 2 dummy (hi-Z) + DATA 8 cycles = 12 cycles
//==============================================================================
module qspi_master #(
    parameter CLK_DIV = 16              // SCK period in clk cycles (even, >= 4)
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,           // 1-clk pulse to begin a frame
    input  wire        rw,              // 0 = write, 1 = read
    input  wire [31:0] wdata,
    output wire [31:0] rdata,           // valid when done pulses (reads)
    output wire        busy,
    output wire        done,

    output wire        sck,
    output wire        cs_n,
    inout  wire [3:0]  io
);

    localparam [7:0] OP_WRITE = 8'h02;
    localparam [7:0] OP_READ  = 8'h03;

    wire        run, tick;
    wire        io_oe;
    wire        tx_load, tx_shift, rx_shift, rx_capture;
    wire [3:0]  tx_nibble, io_in;
    wire [39:0] load_data;

    // Opcode in the top 8 bits so it is sent first
    assign load_data = {(rw ? OP_READ : OP_WRITE), wdata};

    qspi_tick_gen #(.CLK_DIV(CLK_DIV)) u_tick (
        .clk(clk), .rst_n(rst_n), .run(run), .tick(tick)
    );

    qspi_master_ctrl u_ctrl (
        .clk(clk), .rst_n(rst_n),
        .start(start), .rw(rw), .busy(busy), .done(done),
        .tick(tick), .run(run),
        .sck(sck), .cs_n(cs_n), .io_oe(io_oe),
        .tx_load(tx_load), .tx_shift(tx_shift),
        .rx_shift(rx_shift), .rx_capture(rx_capture)
    );

    qspi_tx_shift #(.W(40)) u_tx (
        .clk(clk), .rst_n(rst_n),
        .load(tx_load), .load_data(load_data),
        .shift_en(tx_shift), .nibble_out(tx_nibble)
    );

    qspi_rx_shift #(.W(32)) u_rx (
        .clk(clk), .rst_n(rst_n),
        .shift_en(rx_shift), .nibble_in(io_in),
        .capture(rx_capture), .data(rdata)
    );

    qspi_io_ctrl u_io (
        .oe(io_oe), .nibble_out(tx_nibble), .nibble_in(io_in), .io(io)
    );

endmodule
