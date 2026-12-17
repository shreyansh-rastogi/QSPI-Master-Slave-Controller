`timescale 1ns/1ps
//==============================================================================
// qspi_slave.v  --  SLAVE block 3 of 3: TOP LEVEL (wiring only, no logic)
//
//   sck, cs_n -> qspi_sync -> qspi_slave_ctrl --strobes--> cmd register (rx_shift W=8)
//                                  ^                       write data  (rx_shift W=32)
//                                  |cmd                    read data   (tx_shift W=32)
//                                  +--- cmd register       io control  (io_ctrl)
//
// Frames (SPI mode 0, 4 bits per SCK cycle), matching qspi_master:
//   WRITE (0x02): CMD 2 cycles + DATA 8 cycles (master drives)
//   READ  (0x03): CMD 2 cycles + 2 dummy (hi-Z) + DATA 8 cycles (slave drives)
//
// tx_data must be stable from the moment CS_N falls until the command is
// decoded (hold it for the whole frame to be safe).
//==============================================================================
module qspi_slave (
    input  wire        clk,         // slave's own clock (not SCK)
    input  wire        rst_n,       // synchronous reset, active low

    // QSPI pins (connect to the master's sck, cs_n, io)
    input  wire        sck,
    input  wire        cs_n,
    inout  wire [3:0]  io,

    // user side
    input  wire [31:0] tx_data,     // word returned to the master on a READ
    output wire [31:0] rx_data,     // word received on a WRITE
    output wire        rx_valid     // 1-clk pulse: rx_data holds a new word
);

    wire        sck_rise, sck_fall, cs_high;
    wire        io_oe;
    wire        cmd_shift, tx_load, tx_shift, rx_shift, rx_capture;
    wire [7:0]  cmd;
    wire [3:0]  tx_nibble, io_in;

    qspi_sync u_sync (
        .clk(clk), .rst_n(rst_n), .sck(sck), .cs_n(cs_n),
        .sck_rise(sck_rise), .sck_fall(sck_fall), .cs_high(cs_high)
    );

    qspi_slave_ctrl u_ctrl (
        .clk(clk), .rst_n(rst_n),
        .sck_rise(sck_rise), .sck_fall(sck_fall), .cs_high(cs_high),
        .cmd(cmd),
        .io_oe(io_oe), .rx_valid(rx_valid),
        .cmd_shift(cmd_shift), .tx_load(tx_load), .tx_shift(tx_shift),
        .rx_shift(rx_shift), .rx_capture(rx_capture)
    );

    // Command register: only the live shift register (sr_out) is used
    qspi_rx_shift #(.W(8)) u_cmd (
        .clk(clk), .rst_n(rst_n),
        .shift_en(cmd_shift), .nibble_in(io_in),
        .capture(1'b0), .data(), .sr_out(cmd)
    );

    // Write data: held word appears on rx_data after rx_capture
    qspi_rx_shift #(.W(32)) u_rx (
        .clk(clk), .rst_n(rst_n),
        .shift_en(rx_shift), .nibble_in(io_in),
        .capture(rx_capture), .data(rx_data), .sr_out()
    );

    // Read data
    qspi_tx_shift #(.W(32)) u_tx (
        .clk(clk), .rst_n(rst_n),
        .load(tx_load), .load_data(tx_data),
        .shift_en(tx_shift), .nibble_out(tx_nibble)
    );

    qspi_io_ctrl u_io (
        .oe(io_oe), .nibble_out(tx_nibble), .nibble_in(io_in), .io(io)
    );

endmodule
