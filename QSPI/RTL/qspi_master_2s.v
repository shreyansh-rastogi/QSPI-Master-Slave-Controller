//==============================================================================
// qspi_master_2s.v  --  TWO-SLAVE TOP LEVEL (a thin wrapper, no existing file changes)
//
// It wraps the verified single-slave master (qspi_master) and adds only what a
// second slave needs:
//     slave_sel  input   0 = slave 0, 1 = slave 1  (read when `start` is accepted)
//     cs_n[1:0]  output  one chip-select per slave, active low, never both low
//
//                         +----------------- qspi_master_2s -----------------+
//    start, rw, wdata --> |  qspi_master (unchanged)  --- cs_n_m ---+         |
//    slave_sel ---------> |  sel_q (latched at start) ---------------+--> cs_n[0]
//                         |                                            +--> cs_n[1]
//                         +----------------------------------------------------+
//    sck and io[3:0] are shared by both slaves (one bus, one selected slave).
//
// Rules:
//   * slave_sel is latched when start is accepted (start while not busy). Changing
//     slave_sel during a frame has no effect.
//   * Idle: cs_n = 2'b11. During a frame exactly one bit is low.
//   * The chip-select outputs are registered, so they cannot glitch low on the
//     wrong slave when the selection changes between frames.
//   * Everything else (frame format, timing, gaps) is exactly the single-slave master.
//   * The registered chip selects add one clock of delay to cs_n compared with the
//     single-slave top; the spec margins (2 periods setup / gap) still hold.
//==============================================================================
module qspi_master_2s #(
    parameter CLK_DIV = 16              // SCK period in clk cycles (even, >= 4)
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,           // 1-clk pulse to begin a frame
    input  wire        rw,              // 0 = write, 1 = read
    input  wire        slave_sel,       // 0 = slave 0, 1 = slave 1
    input  wire [31:0] wdata,
    output wire [31:0] rdata,           // valid when done pulses (reads)
    output wire        busy,
    output wire        done,

    output wire        sck,
    output reg  [1:0]  cs_n,            // cs_n[0] -> slave 0, cs_n[1] -> slave 1
    inout  wire [3:0]  io
);

    wire cs_n_m;                        // the single-slave master's chip select
    reg  sel_q;                         // slave chosen for the current frame

    qspi_master #(.CLK_DIV(CLK_DIV)) u_master (
        .clk(clk), .rst_n(rst_n),
        .start(start), .rw(rw), .wdata(wdata),
        .rdata(rdata), .busy(busy), .done(done),
        .sck(sck), .cs_n(cs_n_m), .io(io)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            sel_q <= 1'b0;
            cs_n  <= 2'b11;
        end else begin
            // start is only accepted while the master is not busy
            if (start && !busy) sel_q <= slave_sel;

            // only the selected slave's chip select follows the master's
            cs_n[0] <= cs_n_m | ( sel_q);
            cs_n[1] <= cs_n_m | (~sel_q);
        end
    end

endmodule
