# QSPI-Master-Slave-Controller

A synthesizable **Quad SPI (QSPI) master and slave** written in Verilog-2001, with a **pin-level protocol monitor**, a **three-way scoreboard** and an optional **two-slave** master top. Everything is verified in simulation (Icarus Verilog, Vivado Simulator).

| | |
|---|---|
| Protocol | SPI mode 0 (CPOL = 0, CPHA = 0), 4 data lines (`IO[3:0]`) |
| Frame | 8-bit command + one 32-bit word (read or write) |
| Clocking | Single system clock; `SCK = clk / CLK_DIV` (6.25 MHz at 100 MHz with the default `CLK_DIV = 16`) |
| Slave style | Oversampling slave on its own clock, 2-flip-flop synchronizers on `sck` and `cs_n` |
| Slaves | 1 (`qspi_master`) or 2 (`qspi_master_2s`) on one shared `sck` / `io` bus |
| Language | Verilog-2001 (RTL and testbenches) |

---

## Table of contents

1. [Protocol](#protocol)
2. [Architecture](#architecture)
3. [Repository layout](#repository-layout)
4. [Module interfaces](#module-interfaces)
5. [Getting started](#getting-started)
6. [Verification](#verification)
7. [Design decisions](#design-decisions)
8. [Limitations](#limitations)
9. [Future work](#future-work)
10. [License and author](#license-and-author)

---

## Protocol

### Pins

| Pin | Driven by | Meaning |
|---|---|---|
| `sck` | Master | Serial clock. Idles low, toggles only while a frame is active. |
| `cs_n` | Master | Chip select, active low. One per slave (`cs_n[1:0]` with two slaves). |
| `io[3:0]` | Master, or the selected slave in the read-data phase | Four shared data lines. `io[3]` carries the most significant bit of each nibble. |

### Frames

Each SCK cycle moves 4 bits (one nibble), high nibble first. One data word is 32 bits (8 cycles), the command is 8 bits (2 cycles).

| Frame | Opcode | Cycles 1-2 | Cycles 3-4 | Remaining cycles | Total SCK pulses |
|---|---|---|---|---|---|
| Write | `0x02` | Command (master drives) | none | Data `[31:0]` (master drives), cycles 3-10 | 10 |
| Read | `0x03` | Command (master drives) | 2 dummy cycles, **nobody drives** (`io` = Z) | Data `[31:0]` (slave drives), cycles 5-12 | 12 |

```
Read frame (not to scale)

SCK cycle :  1   2   3   4   5   6   7   8   9  10  11  12
CS_N      :  ____________________________________________   low for the whole frame
IO[3:0]   :  [ CMD  ][ hi-Z ][        DATA[31:0]          ]
driver    :    master  nobody             slave
                       ^                   ^
                 master lets go      slave takes over
```

### SPI mode 0 behaviour

- `sck` idles low.
- The sender changes data on the **falling** edge; the receiver reads it on the **rising** edge, half a period later.
- The first command nibble is already valid before the first rising edge.

### Timing rules (checked by the monitor)

| Rule | Requirement |
|---|---|
| CS_N low before the first SCK rising edge | at least 2 SCK periods |
| CS_N held low after the last SCK falling edge | at least 1 SCK period |
| CS_N high between frames | at least 2 SCK periods |
| SCK while CS_N is high | never toggles |
| IO changes | only while SCK is low; stable at least 1-2 system clocks before each rising edge |
| Bus release | within about 3 system clocks after CS_N rises (the slave notices CS_N through its synchronizer) |

With the default 100 MHz clock and `CLK_DIV = 16`: SCK period 160 ns, CS_N low about 2.1 µs per write frame and 2.4 µs per read frame, and a raw rate of 25 Mbit/s on the data lines.

### Slave behaviour

- A frame to the slave is only valid while its `cs_n` is low.
- Unknown opcode: the slave ignores the whole frame and never drives `io`.
- `cs_n` rising early: the partial frame is discarded and `io` is released. `rx_data` keeps its previous value and `rx_valid` does not pulse.
- `rx_valid` is a one-clock pulse, issued only after a complete write frame.

---

## Architecture

### Master (`qspi_master`)

```mermaid
flowchart LR
    U[user: start, rw, wdata] --> C
    subgraph M[qspi_master]
        T[qspi_tick_gen] -->|tick| C[qspi_master_ctrl FSM]
        C -->|tx_load, tx_shift| TX[qspi_tx_shift]
        C -->|rx_shift, rx_capture| RX[qspi_rx_shift]
        C -->|io_oe| IO[qspi_io_ctrl]
        TX -->|nibble| IO
        IO -->|nibble in| RX
    end
    C --> P[sck, cs_n]
    IO <--> B[io 3:0]
    RX --> R[rdata]
```

| Block | Job |
|---|---|
| `qspi_tick_gen` | One-clock `tick` every `CLK_DIV/2` clocks while a frame runs. Each tick flips SCK. |
| `qspi_master_ctrl` | The only decision-maker: state, counters, `sck`, `cs_n`, output enable, `busy`, `done`, and strobes to the data path. |
| `qspi_tx_shift` | 40-bit register `{opcode, wdata}`, presents the top nibble, shifts by 4. |
| `qspi_rx_shift` | Shift register plus a holding register, so `rdata` never shows a half-received word. |
| `qspi_io_ctrl` | Tri-state: drives `io` when `oe` = 1, releases it (Z) otherwise. |

Master FSM:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CS_SETUP: start
    CS_SETUP --> CMD: 4 ticks
    CMD --> DUMMY: read
    CMD --> DATA: write
    DUMMY --> DATA: 2 cycles
    DATA --> FINISH: 8 cycles
    FINISH --> GAP: 2 ticks
    GAP --> IDLE: 4 ticks
```

### Slave (`qspi_slave`)

| Block | Job |
|---|---|
| `qspi_sync` | 2-flip-flop synchronizers on `sck` and `cs_n`, plus rising/falling edge detection of `sck`. |
| `qspi_slave_ctrl` | FSM: IDLE, CMD, DECODE, DUMMY, RDATA, RLAST, WDATA, WCOMMIT, WAITCS. Decodes the opcode, owns `io_oe` and `rx_valid`. |
| `qspi_rx_shift` (8 bits) | Collects the command (live shift register output). |
| `qspi_rx_shift` (32 bits) | Collects write data, holds the finished word in `rx_data`. |
| `qspi_tx_shift` (32 bits) | Holds `tx_data` and shifts out one nibble per falling edge. |
| `qspi_io_ctrl` | Same tri-state block as the master. |

The slave never uses `sck` as a clock. It treats `sck` and `cs_n` as asynchronous inputs and reacts to their edges about 3 system clocks late, which is why SCK must be much slower than the slave's clock.

### Two-slave top (`qspi_master_2s`)

A thin wrapper around the unchanged `qspi_master`:

```mermaid
flowchart LR
    A[start, rw, wdata, slave_sel] --> W
    subgraph W[qspi_master_2s]
        M[qspi_master] -->|cs_n_m| D[chip select decode, registered]
        S[sel_q latched at start] --> D
    end
    D -->|cs_n 0| S0[slave 0]
    D -->|cs_n 1| S1[slave 1]
    M -->|sck, io| S0
    M -->|sck, io| S1
```

- `slave_sel` is latched when `start` is accepted; changing it during a frame has no effect.
- Idle is `cs_n = 2'b11`; during a frame exactly one bit is low.
- The chip-select outputs are registered to avoid glitches when the selection changes. This adds one clock of delay on `cs_n` compared with the single-slave top; the timing rules above still hold.

---

## Repository layout

```
.
├── README.md
├── master/
│   ├── qspi_master.v            single-slave master top
│   ├── qspi_master_2s.v         two-slave master top (wraps qspi_master)
│   ├── qspi_master_ctrl.v       master FSM
│   └── qspi_tick_gen.v          SCK tick generator
├── slave/
│   ├── qspi_slave.v             slave top
│   ├── qspi_slave_ctrl.v        slave FSM
│   └── qspi_sync.v              synchronizers + edge detection
├── shared/
│   ├── qspi_io_ctrl.v           IO tri-state (master and slave)
│   ├── qspi_rx_shift.v          RX shift + holding register (master and slave)
│   └── qspi_tx_shift.v          TX shift register (master and slave)
└── tb/
    ├── qspi_monitor.v           passive pin-level monitor (simulation only)
    ├── tb_qspi.v                basic single-slave testbench
    ├── tb_qspi_mon.v            single slave + monitor + three-way scoreboard
    ├── tb_slave_bfm.v           slave-only tests with a hand-driven master
    ├── tb_qspi_2slave.v         detailed two-slave testbench
    └── tb_qspi_2slave_demo.v    short, readable two-slave demo
```

`rtl` = the ten files in `master/`, `slave/` and `shared/`. `qspi_monitor.v` uses `real` values, `$realtime` and delays: it is **not synthesizable** and belongs in simulation sources only.

---

## Module interfaces

### `qspi_master` (parameter `CLK_DIV`, default 16, must be even and at least 4)

| Port | Dir | Width | Description |
|---|---|---|---|
| `clk` | in | 1 | System clock |
| `rst_n` | in | 1 | Synchronous reset, active low |
| `start` | in | 1 | One-clock pulse to begin a frame. Ignored while `busy` is high. |
| `rw` | in | 1 | 0 = write, 1 = read |
| `wdata` | in | 32 | Word to send (latched at `start`) |
| `rdata` | out | 32 | Word received; valid when `done` pulses after a read |
| `busy` | out | 1 | High from `start` until the CS_N-high gap has finished |
| `done` | out | 1 | One-clock pulse when the frame is finished |
| `sck` | out | 1 | Serial clock |
| `cs_n` | out | 1 | Chip select, active low |
| `io` | inout | 4 | Shared data lines |

### `qspi_master_2s`

Same as `qspi_master`, plus `slave_sel` (in, 1 bit: 0 = slave 0, 1 = slave 1), and `cs_n` becomes a 2-bit output `cs_n[1:0]`.

### `qspi_slave`

| Port | Dir | Width | Description |
|---|---|---|---|
| `clk` | in | 1 | Slave's own clock (not SCK); use at least about 8x SCK |
| `rst_n` | in | 1 | Synchronous reset, active low |
| `sck` | in | 1 | Serial clock from the master |
| `cs_n` | in | 1 | Chip select from the master |
| `io` | inout | 4 | Shared data lines |
| `tx_data` | in | 32 | Word returned on a read. Hold it stable from the moment `cs_n` falls until the command has been decoded (simplest: for the whole frame). |
| `rx_data` | out | 32 | Last complete word received on a write |
| `rx_valid` | out | 1 | One-clock pulse: `rx_data` holds a new word |

---

## Getting started

### Vivado (simulation)

1. Create an **RTL Project** (any 7-series part is fine for simulation; leave "extensible Vitis platform" unchecked).
2. Add the ten files from `master/`, `slave/` and `shared/` as **Design Sources**.
3. Add the files from `tb/` as **Simulation Sources**.
4. Right-click the testbench you want and choose **Set as Top**.
5. **Run Simulation, Run Behavioral Simulation**, then **Run All** (or `run all` in the Tcl console).
6. Look for `ALL TESTS PASSED` in the console.

Do not add duplicate copies of the same modules to the project (Vivado reports "module defined twice").

### Icarus Verilog (command line)

Run from the repository root. Each command compiles and then simulates; replace the testbench name as needed.

```bash
# short two-slave demo (readable log)
iverilog -g2005 -s tb_qspi_2slave_demo -o sim tb/tb_qspi_2slave_demo.v master/*.v slave/*.v shared/*.v
vvp sim

# detailed two-slave test (needs the monitor)
iverilog -g2005 -s tb_qspi_2slave -o sim tb/tb_qspi_2slave.v tb/qspi_monitor.v master/*.v slave/*.v shared/*.v
vvp sim

# change the SCK divider
iverilog -g2005 -s tb_qspi_mon -Ptb_qspi_mon.CLK_DIV=32 -o sim tb/tb_qspi_mon.v tb/qspi_monitor.v master/*.v slave/*.v shared/*.v
vvp sim
```

### Testbenches

| Testbench | What it shows | Needs `qspi_monitor.v` |
|---|---|---|
| `tb_qspi` | Directed, corner and random reads/writes, single slave | no |
| `tb_qspi_mon` | Same with the pin-level monitor and three-way scoreboard; start while busy; reset mid-frame | yes |
| `tb_slave_bfm` | Slave against a hand-driven master: unknown opcode, aborted frames, reset mid-read, back-to-back frames | yes |
| `tb_qspi_2slave` | Detailed two-slave test: chip-select isolation, `slave_sel` changes while busy, random mix, reset mid-frame | yes |
| `tb_qspi_2slave_demo` | Five readable steps for a walkthrough (writes and reads to each slave, back-to-back) | no |

### Synthesis

Synthesize the blocks separately, one top at a time: `qspi_master` (or `qspi_master_2s`) and `qspi_slave`. The `io` bus is a tri-state net: it must be a real top-level pin, because 7-series fabric has no internal tri-state buffers. Never use a testbench or `qspi_monitor.v` as a synthesis top. A minimal clock constraint:

```
create_clock -period 10.000 -name clk [get_ports clk]
```

### Changing the board clock

`SCK = clk / CLK_DIV`. Choose `CLK_DIV` for the SCK you want, then update three places: the testbench clock period (`always #5 clk = ~clk;` and `CLK_NS`), the `create_clock` line, and `CLK_DIV`. The logic itself does not change.

| Board clock | `CLK_DIV` 16 | `CLK_DIV` 8 |
|---|---|---|
| 100 MHz | 6.25 MHz | 12.5 MHz |
| 200 MHz | 12.5 MHz | 25 MHz |
| 12 MHz | 0.75 MHz | 1.5 MHz |

---

## Verification

Verification is independent of the RTL where it matters. The monitor sees only `sck`, `cs_n` and `io`.

### Three-way scoreboard

For every frame the testbench compares three views of the same word:

1. **Intent**: what the testbench asked for (`wdata`, or the slave's `tx_data` for a read).
2. **Pins**: what the monitor decoded from `sck`, `cs_n` and `io` alone.
3. **Result**: what the receiving block reported (slave `rx_data` on a write, master `rdata` on a read).

It also checks the frame count, opcode, SCK pulse count, one-clock widths of `done` and `rx_valid`, and (two-slave testbench) that the right chip select went low, the other slave did not react, and only the selected slave drove `io`.

### Protocol monitor rules

| Code | Rule |
|---|---|
| E01 | SCK must not toggle while CS_N is high |
| E02 | CS_N low at least 2 SCK periods before the first rising edge |
| E03 | CS_N high at least 2 SCK periods between frames |
| E04 | CS_N held low at least 1 SCK period after the last falling edge |
| E05 | Write = 10 SCK pulses, read = 12 |
| E06 | The two read dummy cycles must be undriven (all Z) |
| E07 | Driven phases must carry clean 0/1 values (no X or Z) |
| E08 | SCK idle low at CS_N falling and rising |
| E09 | SCK period and 50 % duty |
| E10 | IO stable before each rising edge |
| E11 | IO changes only while SCK is low |
| E12 | Bus released within a guard time after CS_N rises |
| E14 | A CS_N pulse with no SCK pulses |
| E15 | Nobody drives after an unknown opcode |

The input `abort_ok` downgrades the frame-shape rules (E04, E05, E08, E09, E10, E11) to warnings while a deliberate abort or reset is in progress.

### Results

| Check | Result |
|---|---|
| Functional tests, all testbenches | All pass in Icarus Verilog 12 at `CLK_DIV` 8, 16 and 32 (12 and 24 on the monitor testbenches) |
| `CLK_DIV = 8` | Passes with `IO_SETUP_CLKS = 1`: only one system clock of margin remains on read data (the default policy asks for two). `CLK_DIV = 16` is the recommended default. |
| Bug injection, single slave | 12 of 14 injected bugs caught (CS setup, gap and hold, dummy cycles, driving in the dummy phase, wrong opcode, TX nibble order, slave drives after unknown opcode, `rx_valid` too wide, skipped nibble, bus not released, write published early). |
| Bug injection, two slaves | 6 of 6 caught (swapped chip selects, `slave_sel` not latched, both slaves selected, re-latch while busy, reset not releasing chip selects, inverted select). |
| Synthesis check (Yosys, generic cells) | Both tops synthesize; no latches; no combinational loops; about 135 flip-flops (master) and 120 (slave). |
| Vivado Simulator 2025.2 | `tb_qspi` verified. The monitor-based and two-slave testbenches use the same Verilog-2001 constructs. |

The two bugs not caught change only which internal clock edge a register uses (master samples read data on the falling edge, slave samples write data on the falling edge). Their pin traffic is identical to the correct design in this timing model, so no pin-level check can detect them.

---

## Design decisions

- **One clock.** The master generates SCK from a counter and treats it as an output register; SCK is never used as a clock inside the master. This avoids a second clock domain inside the design.
- **Oversampling slave.** The slave runs on its own clock and watches synchronized `sck` / `cs_n`. It is simple and easy to verify, at the cost of a maximum SCK of roughly clk/8.
- **Explicit turnaround.** Two undriven dummy cycles separate the master's command from the slave's data, so the two sides never drive `io` at the same time. The monitor checks this on the pins.
- **Registered chip selects (two-slave top).** Outputs change only on a clock edge, so the wrong slave's chip select cannot glitch low when the selection changes.
- **Modular blocks.** One module per job (tick, FSM, TX, RX, IO, sync). Each can be debugged and tested on its own, and the structure matches the block diagrams.
- **Two-layer master.** `qspi_master_2s` adds slave selection around the unchanged, fully verified `qspi_master`. No existing RTL file changed when the second slave was added.

---

## Limitations

- SPI **mode 0 only**. Modes 1 to 3 are not implemented.
- One **32-bit word per frame**; no length field, burst or address phase.
- `CLK_DIV` must be even and at least 4; 8 or more is recommended (16 default). The slave clock should be at least about 8 times SCK.
- Both slaves share one `CLK_DIV` (no per-device settings).
- `tx_data` must be stable from `cs_n` falling until the command has been decoded.
- No slave-initiated requests: no interrupt, ready or wait-state mechanism. The master is the only initiator.
- Simulation verified; **not tested on hardware**. Both blocks on one FPGA cannot share the `io` bus internally (no internal tri-state); a board demo needs the bus brought out to pins.
- No timing constraints beyond the clock; input and output delays are not constrained.

---

## Future work

- `CPOL` / `CPHA` parameters (mode 3 first).
- An `N_SLAVES` parameter and a single `qspi_master` top with a `cs_n` vector.
- SystemVerilog assertions mirroring the monitor rules.
- An address phase and burst length for flash-style access.
- A bus wrapper (AXI-Lite or APB) with a slave-select register.
- Hardware bring-up on an FPGA board with timing constraints.

---

## License and author

License: not yet specified. Add a `LICENSE` file before publishing (MIT or Apache-2.0 are common choices).

Author: _add your name and institution here_.
