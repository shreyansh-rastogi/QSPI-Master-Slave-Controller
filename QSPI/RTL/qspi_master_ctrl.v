`timescale 1ns/1ps
//==============================================================================
// qspi_master_ctrl.v  --  block 2 of 6: CONTROLLER (the FSM)
//
// Job: the only decision-maker. It owns the state, the counters, and the
//      SCK / CS_N / io_oe / busy / done registers. It tells the other blocks
//      what to do using one-clock "strobes":
//          tx_load    load {opcode, wdata} into the TX shift register
//          tx_shift   move the TX register to the next nibble
//          rx_shift   take the nibble on IO into the RX shift register
//          rx_capture copy the finished RX word to rdata
//
// States:  IDLE -> CS_SETUP -> CMD -> (DUMMY, reads only) -> DATA
//               -> FINISH -> GAP -> IDLE
//
// Edge rules (SPI mode 0):
//   falling tick (SCK 1->0): launch next nibble, count the finished cycle
//   rising  tick (SCK 0->1): sample IO (read data only)
//
// Debug tip: watch `state`, `cyc_cnt`, `wait_cnt` and the strobes together.
//==============================================================================
module qspi_master_ctrl (
    input  wire clk,
    input  wire rst_n,

    // user side
    input  wire start,              // 1-clk pulse: begin a frame (IDLE only)
    input  wire rw,                 // 0 = write, 1 = read
    output reg  busy,               // high from start until the gap ends
    output reg  done,               // 1-clk pulse: frame finished

    // tick generator
    input  wire tick,
    output wire run,                // 1 whenever the FSM is not idle

    // QSPI pins controlled here
    output reg  sck,
    output reg  cs_n,
    output reg  io_oe,              // 1 = master drives IO

    // strobes to the data path
    output wire tx_load,
    output wire tx_shift,
    output wire rx_shift,
    output wire rx_capture
);

    //--------------------------------------------------------------------------
    // Frame shape and waiting times (change them here, nowhere else)
    //--------------------------------------------------------------------------
    localparam CMD_CYCLES    = 2;   // 8 command bits / 4 lines
    localparam DUMMY_CYCLES  = 2;   // undriven turnaround cycles (reads)
    localparam DATA_CYCLES   = 8;   // 32 data bits / 4 lines
    localparam SETUP_TICKS   = 4;   // CS_N low -> first SCK edge = 2 SCK periods
    localparam FINISH_TICKS  = 2;   // last SCK fall -> CS_N high = 1 SCK period
    localparam GAP_TICKS     = 4;   // CS_N high -> next frame     = 2 SCK periods

    localparam [2:0] S_IDLE     = 3'd0,
                     S_CS_SETUP = 3'd1,
                     S_CMD      = 3'd2,
                     S_DUMMY    = 3'd3,
                     S_DATA     = 3'd4,
                     S_FINISH   = 3'd5,
                     S_GAP      = 3'd6;

    reg [2:0] state;
    reg [2:0] wait_cnt;             // ticks waited in CS_SETUP / FINISH / GAP
    reg [3:0] cyc_cnt;              // finished SCK cycles in CMD / DUMMY / DATA
    reg       rw_q;                 // rw saved for the whole frame

    wire rise_tick = tick & ~sck;   // this tick will take SCK 0 -> 1
    wire fall_tick = tick &  sck;   // this tick will take SCK 1 -> 0

    //--------------------------------------------------------------------------
    // Outputs that are simple functions of state / ticks
    //--------------------------------------------------------------------------
    assign run        = (state != S_IDLE);

    assign tx_load    = (state == S_IDLE) && start;

    assign tx_shift   = fall_tick &&
                        ((state == S_CMD) || (state == S_DATA && !rw_q));

    assign rx_shift   = rise_tick && (state == S_DATA) && rw_q;

    assign rx_capture = (state == S_FINISH) && tick &&
                        (wait_cnt == FINISH_TICKS - 1) && rw_q;

    //--------------------------------------------------------------------------
    // State machine
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            sck      <= 1'b0;
            cs_n     <= 1'b1;
            io_oe    <= 1'b0;
            busy     <= 1'b0;
            done     <= 1'b0;
            wait_cnt <= 3'd0;
            cyc_cnt  <= 4'd0;
            rw_q     <= 1'b0;
        end else begin
            done <= 1'b0;                       // done is a 1-clk pulse

            case (state)

                // Bus quiet. A start pulse begins a frame.
                S_IDLE: begin
                    sck   <= 1'b0;
                    cs_n  <= 1'b1;
                    io_oe <= 1'b0;
                    if (start) begin
                        rw_q     <= rw;
                        cs_n     <= 1'b0;       // select the slave
                        busy     <= 1'b1;
                        wait_cnt <= 3'd0;
                        cyc_cnt  <= 4'd0;
                        state    <= S_CS_SETUP;
                    end
                end

                // CS_N low, SCK still low. After SETUP_TICKS, start driving IO
                // (first command nibble is already on top of the TX register).
                S_CS_SETUP: if (tick) begin
                    if (wait_cnt == SETUP_TICKS - 1) begin
                        wait_cnt <= 3'd0;
                        io_oe    <= 1'b1;
                        state    <= S_CMD;
                    end else begin
                        wait_cnt <= wait_cnt + 3'd1;
                    end
                end

                // SCK pulses. Every tick flips SCK. A phase ends on the
                // falling tick of its last cycle.
                S_CMD, S_DUMMY, S_DATA: if (tick) begin
                    sck <= ~sck;
                    if (sck) begin              // falling tick
                        case (state)
                            S_CMD: begin
                                if (cyc_cnt == CMD_CYCLES - 1) begin
                                    cyc_cnt <= 4'd0;
                                    if (rw_q) begin
                                        io_oe <= 1'b0;      // read: let go of IO
                                        state <= S_DUMMY;
                                    end else begin
                                        state <= S_DATA;    // write: keep driving
                                    end
                                end else begin
                                    cyc_cnt <= cyc_cnt + 4'd1;
                                end
                            end

                            S_DUMMY: begin
                                if (cyc_cnt == DUMMY_CYCLES - 1) begin
                                    cyc_cnt <= 4'd0;
                                    state   <= S_DATA;
                                end else begin
                                    cyc_cnt <= cyc_cnt + 4'd1;
                                end
                            end

                            S_DATA: begin
                                if (cyc_cnt == DATA_CYCLES - 1) begin
                                    cyc_cnt  <= 4'd0;
                                    io_oe    <= 1'b0;
                                    wait_cnt <= 3'd0;
                                    state    <= S_FINISH;
                                end else begin
                                    cyc_cnt <= cyc_cnt + 4'd1;
                                end
                            end

                            default: ;
                        endcase
                    end
                end

                // SCK low, IO released. After FINISH_TICKS raise CS_N and
                // pulse done (rx_capture copies the word at the same moment).
                S_FINISH: if (tick) begin
                    if (wait_cnt == FINISH_TICKS - 1) begin
                        wait_cnt <= 3'd0;
                        cs_n     <= 1'b1;
                        done     <= 1'b1;
                        state    <= S_GAP;
                    end else begin
                        wait_cnt <= wait_cnt + 3'd1;
                    end
                end

                // CS_N stays high for GAP_TICKS. busy stays high meanwhile, so
                // a new start cannot arrive too early.
                S_GAP: if (tick) begin
                    if (wait_cnt == GAP_TICKS - 1) begin
                        wait_cnt <= 3'd0;
                        busy     <= 1'b0;
                        state    <= S_IDLE;
                    end else begin
                        wait_cnt <= wait_cnt + 3'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
