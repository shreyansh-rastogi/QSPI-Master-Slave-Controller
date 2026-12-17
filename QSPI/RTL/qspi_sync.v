`timescale 1ns/1ps
//==============================================================================
// qspi_sync.v  --  SLAVE block 1 of 3: SYNCHRONIZER + EDGE DETECTOR
//
// Job: the slave does not share the master's clock. SCK and CS_N arrive at an
//      unrelated moment, so each is passed through 2 flip-flops (a
//      "synchronizer") before anything else looks at it. A third flip-flop
//      remembers the previous SCK value so edges can be detected.
//
// Outputs (all 1-clk strobes/levels in the slave's own clk domain):
//      sck_rise : synchronized SCK just went 0 -> 1   (READ the bus now)
//      sck_fall : synchronized SCK just went 1 -> 0   (LAUNCH the next nibble)
//      cs_high  : synchronized CS_N is high           (no frame in progress)
//
// Cost: every edge is noticed about 3 clk cycles late. That is why SCK has to
//       be much slower than clk (CLK_DIV = 16 gives plenty of room).
//
// Debug tip: sck_rise / sck_fall should each pulse once per SCK edge, about
//            3 clk after the real edge.
//==============================================================================
module qspi_sync (
    input  wire clk,
    input  wire rst_n,
    input  wire sck,                // raw SCK from the master
    input  wire cs_n,               // raw CS_N from the master
    output wire sck_rise,
    output wire sck_fall,
    output wire cs_high
);

    reg sck_s1, sck_s2, sck_s3;     // sck_s3 = previous value of sck_s2
    reg cs_s1,  cs_s2;

    always @(posedge clk) begin
        if (!rst_n) begin
            sck_s1 <= 1'b0;  sck_s2 <= 1'b0;  sck_s3 <= 1'b0;   // SCK idles low
            cs_s1  <= 1'b1;  cs_s2  <= 1'b1;                    // CS_N idles high
        end else begin
            sck_s1 <= sck;     sck_s2 <= sck_s1;   sck_s3 <= sck_s2;
            cs_s1  <= cs_n;    cs_s2  <= cs_s1;
        end
    end

    assign sck_rise = ( sck_s2) & (~sck_s3);
    assign sck_fall = (~sck_s2) & ( sck_s3);
    assign cs_high  = cs_s2;

endmodule
