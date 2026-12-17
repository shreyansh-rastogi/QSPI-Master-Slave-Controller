`timescale 1ns/1ps
//==============================================================================
// qspi_slave_ctrl.v  --  SLAVE block 2 of 3: CONTROLLER (the FSM)
//
// Job: the only decision-maker in the slave. It follows the frame using the
//      synchronized SCK edges, decodes the command, and tells the data path
//      what to do with one-clock strobes:
//          cmd_shift   take a command nibble from IO
//          tx_load     load tx_data into the TX shift register (read frames)
//          tx_shift    move the TX register to the next nibble
//          rx_shift    take a write-data nibble from IO
//          rx_capture  copy the finished write word to rx_data
//      It also owns io_oe (1 = slave drives IO) and the rx_valid pulse.
//
// States:
//   IDLE -> CMD -> DECODE -+-> DUMMY -> RDATA -> RLAST -> WAITCS   (opcode 0x03)
//                          +-> WDATA -> WCOMMIT ---------> WAITCS  (opcode 0x02)
//                          +-> WAITCS                              (unknown)
//
// Rules from our spec:
//   * The slave drives IO only in RDATA/RLAST (read data).
//   * Unknown opcode: ignore the frame, never drive IO.
//   * CS_N high at any time: drop the frame, release IO, go to IDLE.
//   * rx_valid is a ONE-clock pulse, only after a complete write frame.
//
// Debug tip: watch `state`, `cyc`, `lcnt` and the strobes together.
//==============================================================================
module qspi_slave_ctrl (
    input  wire       clk,
    input  wire       rst_n,

    // from qspi_sync
    input  wire       sck_rise,
    input  wire       sck_fall,
    input  wire       cs_high,

    // from the command register
    input  wire [7:0] cmd,

    // control outputs
    output reg        io_oe,        // 1 = slave drives IO
    output reg        rx_valid,     // 1-clk pulse: rx_data is a new word

    // strobes to the data path
    output wire       cmd_shift,
    output wire       tx_load,
    output wire       tx_shift,
    output wire       rx_shift,
    output wire       rx_capture
);

    localparam [7:0] OP_WRITE = 8'h02;      // must match the master
    localparam [7:0] OP_READ  = 8'h03;

    localparam CMD_NIBBLES   = 2;           // 8 command bits / 4 lines
    localparam DUMMY_CYCLES  = 2;           // undriven cycles in a read
    localparam DATA_NIBBLES  = 8;           // 32 data bits / 4 lines

    localparam [3:0] S_IDLE   = 4'd0,
                     S_CMD    = 4'd1,
                     S_DECODE = 4'd2,
                     S_DUMMY  = 4'd3,
                     S_RDATA  = 4'd4,
                     S_RLAST  = 4'd5,
                     S_WDATA  = 4'd6,
                     S_WCOMMIT= 4'd7,
                     S_WAITCS = 4'd8;

    reg [3:0] state;
    reg [2:0] cyc;                  // nibbles / cycles counted inside a phase
    reg [2:0] lcnt;                 // read nibbles launched so far

    //--------------------------------------------------------------------------
    // Strobes (all blocked while CS_N is high)
    //--------------------------------------------------------------------------
    assign cmd_shift  = (state == S_CMD)    && sck_rise && !cs_high;
    assign tx_load    = (state == S_DECODE) && (cmd == OP_READ) && !cs_high;
    // First read nibble is already on top after tx_load; later ones need a shift
    assign tx_shift   = (state == S_RDATA)  && sck_fall && (lcnt != 3'd0) && !cs_high;
    assign rx_shift   = (state == S_WDATA)  && sck_rise && !cs_high;
    assign rx_capture = (state == S_WCOMMIT) && !cs_high;

    //--------------------------------------------------------------------------
    // State machine
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            cyc      <= 3'd0;
            lcnt     <= 3'd0;
            io_oe    <= 1'b0;
            rx_valid <= 1'b0;
        end else begin
            rx_valid <= 1'b0;                       // pulse only

            if (cs_high) begin
                // No frame in progress. Also aborts a partial frame.
                state <= S_IDLE;
                io_oe <= 1'b0;
                cyc   <= 3'd0;
                lcnt  <= 3'd0;
            end else begin
                case (state)

                    // CS_N just went low: a frame is starting
                    S_IDLE: begin
                        cyc   <= 3'd0;
                        lcnt  <= 3'd0;
                        state <= S_CMD;
                    end

                    // Two rising edges = two command nibbles (cmd_shift)
                    S_CMD: if (sck_rise) begin
                        if (cyc == CMD_NIBBLES - 1) begin
                            cyc   <= 3'd0;
                            state <= S_DECODE;
                        end else begin
                            cyc <= cyc + 3'd1;
                        end
                    end

                    // The command register is full now: pick the frame type
                    S_DECODE: begin
                        if      (cmd == OP_WRITE) state <= S_WDATA;
                        else if (cmd == OP_READ)  state <= S_DUMMY;
                        else                      state <= S_WAITCS;   // unknown
                    end

                    // Write: 8 rising edges = 8 data nibbles (rx_shift)
                    S_WDATA: if (sck_rise) begin
                        if (cyc == DATA_NIBBLES - 1) begin
                            cyc   <= 3'd0;
                            state <= S_WCOMMIT;
                        end else begin
                            cyc <= cyc + 3'd1;
                        end
                    end

                    // Write: last nibble is in the shift register, publish it
                    S_WCOMMIT: begin
                        rx_valid <= 1'b1;           // rx_capture fires this clk
                        state    <= S_WAITCS;
                    end

                    // Read: two cycles where nobody drives IO
                    S_DUMMY: if (sck_rise) begin
                        if (cyc == DUMMY_CYCLES - 1) begin
                            cyc   <= 3'd0;
                            lcnt  <= 3'd0;
                            state <= S_RDATA;
                        end else begin
                            cyc <= cyc + 3'd1;
                        end
                    end

                    // Read: start driving at the next falling edge, then one
                    // new nibble at every falling edge (8 nibbles in total)
                    S_RDATA: if (sck_fall) begin
                        io_oe <= 1'b1;
                        if (lcnt == DATA_NIBBLES - 1) begin
                            lcnt  <= 3'd0;
                            state <= S_RLAST;
                        end else begin
                            lcnt <= lcnt + 3'd1;
                        end
                    end

                    // Read: master samples the last nibble, then we let go
                    S_RLAST: if (sck_fall) begin
                        io_oe <= 1'b0;
                        state <= S_WAITCS;
                    end

                    // Frame finished or ignored: wait for CS_N to go high
                    S_WAITCS: ;

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

endmodule
