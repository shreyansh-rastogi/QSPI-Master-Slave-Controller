`timescale 1ns/1ps
//==============================================================================
// qspi_tick_gen.v  --  block 1 of 6: TICK GENERATOR
//
// Job: make a 1-clk pulse ("tick") every CLK_DIV/2 clk cycles while `run` is 1.
//      Two ticks = one SCK period. The controller flips SCK on each tick.
//
// Debug tip: with run = 1, tick must pulse every HALF clk cycles, exactly.
//            With run = 0 the counter is held at 0 and tick stays 0.
//==============================================================================
module qspi_tick_gen #(
    parameter CLK_DIV = 16          // SCK period in clk cycles (even, >= 4)
)(
    input  wire clk,
    input  wire rst_n,              // synchronous reset, active low
    input  wire run,                // 1 = count, 0 = hold at 0
    output wire tick                // 1-clk pulse every CLK_DIV/2 clk cycles
);

    localparam HALF = CLK_DIV / 2;

    reg [15:0] cnt;

    assign tick = run && (cnt == HALF - 1);

    always @(posedge clk) begin
        if (!rst_n || !run) cnt <= 16'd0;        // idle: hold at 0
        else if (tick)      cnt <= 16'd0;        // wrap after each tick
        else                cnt <= cnt + 16'd1;
    end

    // Simulation-only check of the parameter (ignored by synthesis)
    // synthesis translate_off
    initial begin
        if ((CLK_DIV % 2) != 0 || CLK_DIV < 4) begin
            $display("ERROR: qspi_tick_gen CLK_DIV must be even and >= 4 (got %0d)", CLK_DIV);
            $finish;
        end
    end
    // synthesis translate_on

endmodule
