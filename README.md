# FPGA Communication Subsystem

A synthesizable, parameterized multi-protocol serial communication IP subsystem in SystemVerilog integrating **UART (TX/RX)**, **SPI Master (Modes 0–3)**, **I2C Master (with Repeated-START and clock stretching)**, **FWFT Synchronous FIFOs**, a **32-bit Register Control Interface**, and an autonomous **Hardware UART-to-SPI/I2C Sensor Command Bridge**.

## Engineering Problem Solved
Embedded FPGA systems routinely bridge host control interfaces (PC/MCU over UART) to external board sensors (SPI accelerometers/ADCs, I2C temperature/IMU sensors) without instantiating a soft-core CPU. This subsystem solves that problem in pure synthesizable RTL: providing both a software-accessible register interface and a hardware command-parser bridge capable of executing framed SPI and I2C sensor reads/writes autonomously over UART.

## Key Features
- **Configurable UART TX/RX (`uart_tx.sv`, `uart_rx.sv`)**: Runtime 16-bit baud divider, 7/8-bit data width, none/even/odd parity, 1/2 stop bits, 2-FF input synchronizer, start-bit glitch rejection, and framing/parity error reporting.
- **Full-Duplex SPI Master (`spi_master.sv`)**: All 4 `CPOL`/`CPHA` modes (0–3), configurable SCLK divider, multi-CS support, and CS-hold burst framing.
- **Open-Drain I2C Master (`i2c_master.sv`)**: 4-phase quarter-bit FSM supporting START, Repeated-START (`Sr`), STOP, ACK/NACK detection, and slave clock stretching via split `_i`/`_oe` open-drain controls.
- **FWFT Synchronous FIFOs (`sync_fifo.sv`)**: Parameterized depth/width with `full`, `empty`, `almost_full`, `almost_empty`, occupancy count, and sticky `overflow_err`/`underflow_err`.
- **Register File & Hardware Bridge (`comm_regfile.sv`, `comm_cmd_bridge.sv`)**: 32-bit control/status register map plus autonomous binary-framed UART-to-SPI/I2C bridge (`[0xAA][CMD][ARGS...] -> [0x55][CMD][STATUS][DATA]`).

## System Architecture

```mermaid
flowchart LR
    HOST["Host PC / MCU<br/>(UART Serial)"] -->|uart_rx_pin| URX["uart_rx<br/>(2-FF Sync + Framing/Parity)"]
    URX --> RXF["sync_fifo<br/>(UART RX 16x8)"]
    RXF --> MUX{"Bridge / Reg<br/>Control Mux"}
    TXF["sync_fifo<br/>(UART TX 16x8)"] --> UTX["uart_tx<br/>(7/8b, Parity, 1/2 Stop)"]
    UTX -->|uart_tx_pin| HOST

    REG["comm_regfile<br/>(32-bit Control/Status)"] <--> MUX
    BR["comm_cmd_bridge<br/>(UART->SPI/I2C Parser FSM)"] <--> MUX
    MUX --> TXF

    MUX <--> SPI["spi_master<br/>(Modes 0-3, Multi-CS)"]
    MUX <--> I2C["i2c_master<br/>(Open-Drain, Sr, Stretch)"]

    SPI <-->|SCLK/MOSI/MISO/CS_N| SPIS["External SPI Sensor"]
    I2C <-->|SCL/SDA Open-Drain| I2CS["External I2C Sensor"]
```

## Module Hierarchy
```text
comm_subsystem_top
├── comm_regfile         (32-bit control, config, status & sticky error registers)
├── sync_fifo (TX)       (16x8 FWFT UART transmit buffer)
├── uart_tx              (Configurable UART transmitter)
├── uart_rx              (Configurable UART receiver with 2-FF sync)
├── sync_fifo (RX)       (16x8 FWFT UART receive buffer)
├── spi_master           (4-mode SPI master with CS-hold burst support)
├── i2c_master           (Open-drain I2C master with Sr & clock stretching)
└── comm_cmd_bridge      (Autonomous UART command parser -> SPI/I2C sensor bridge)
```

## Design Methodology
- Single synchronous clock domain (`clk`) with active-low reset (`rst_n`), explicit 2-FF synchronizers on asynchronous external inputs (`uart_rx_pin`, `i2c_scl_i`, `i2c_sda_i`), and fully registered FSM outputs to eliminate combinational latches and glitches.
- Clean SystemVerilog-2012 RTL verified lint-free under `verilator --lint-only -Wall`, simulated under Icarus Verilog (`-g2012 -Wall`), synthesized in Yosys, and fully mapped, placed, routed, and timing-analyzed in Intel Quartus Prime Lite 18.1.

## Technologies Used
- **RTL**: SystemVerilog-2012
- **Simulation & Lint**: Icarus Verilog (`iverilog`/`vvp`), Verilator (`--lint-only -Wall`)
- **FPGA Synthesis & STA**: Intel Quartus Prime Lite 18.1 (`EP4CE115F29C7`, Cyclone IV E), Yosys (open-source synthesis check), AMD Vivado Tcl/XDC scripts (Arty A7-35T, reproducible template)
- **Visualization & CI**: Python 3.13 + Matplotlib (waveform plotting), GitHub Actions

## Verification Methodology
Three self-checking SystemVerilog testbenches verify unit and integrated behavior:
1. **`testbench/tb_uart.sv`**: Directed and randomized payloads across `8N1`, `8E1`, `8O1`, and `7E2` modes, runtime baud switching, parity error injection, framing error injection, 3-cycle start-bit glitch rejection, and mid-frame reset recovery (**59/59 PASS**).
2. **`testbench/tb_spi_i2c.sv`**: `sync_fifo` fill/drain/overflow/underflow/clear checks, `spi_master` across all 4 `CPOL`/`CPHA` modes with randomized sensor register writes/reads, and `i2c_master` Repeated-START read, write/readback with slave clock stretching, and invalid-address NACK detection (**49/49 PASS**).
3. **`testbench/tb_comm_subsystem.sv`**: End-to-end integration test driving live UART frames into `comm_subsystem_top`, communicating with behavioral `sim_spi_sensor` and `sim_i2c_sensor`, verifying response frames, sticky error flags in `STATUS`, and unknown-command error handling (**14/14 PASS**).

### Simulated Protocol Waveform (UART -> SPI & I2C Sensor Demo)
![Communication Subsystem Bridge Waveform](docs/waveform_bridge_demo.png)

## Validation Status

| Check | Tool / Target | Status | Details |
|---|---|---|---|
| Unit & System Simulation | Icarus Verilog (`-g2012 -Wall`) | **PASS** | 122 / 122 self-checking assertions passed (0 failures, 0 warnings) |
| RTL Lint | Verilator (`--lint-only -Wall`) | **PASS** | 0 errors, 0 warnings on `comm_subsystem_top` |
| Open-Source Synthesis | Yosys (`synth`) | **PASS** | Clean elaboration and synthesis |
| FPGA Synthesis & P&R | Intel Quartus Prime Lite 18.1 (`EP4CE115F29C7`) | **PASS** | 983 LEs (<1%), 604 FFs, 256 mem bits, 0 DSP |
| Static Timing Analysis | Quartus TimeQuest (Slow 1200mV 85C) | **PASS** | WNS = +9.936 ns @ 50 MHz, **Fmax = 99.36 MHz** |
| Vivado Synthesis (Artix-7) | AMD Vivado (`scripts/synth_vivado.tcl`) | **NOT RUN** | Reproducible script provided; Vivado not installed on host |
| Physical Board Hardware | DE2-115 / Arty A7 | **NOT APPLICABLE** | No physical FPGA board connected |

## Synthesis & Timing Results (Intel Quartus Prime Lite 18.1)
Target: **Intel Cyclone IV E `EP4CE115F29C7`** (50.0 MHz constraint, `constraints/cyclone4e.sdc`)

| Metric | Measured Result | Utilization |
|---|---|---|
| Total Logic Elements | **983** / 114,480 | < 1% |
| Combinational Functions | **891** / 114,480 | < 1% |
| Dedicated Logic Registers | **604** / 114,480 | < 1% |
| Memory Bits | **256** / 3,981,312 | < 1% |
| Embedded 9-bit Multipliers | **0** / 532 | 0% |
| Worst Setup Slack (Slow 85C @ 50 MHz) | **+9.936 ns** (TNS = 0.000 ns) | PASS |
| Worst Hold Slack (Slow 85C / Fast 0C) | **+0.318 ns / +0.116 ns** | PASS |
| Restricted Fmax (Slow 85C) | **99.36 MHz** | 1.99x target |
| Synchronizer Chains Detected | **3** (2-FF chains) | Clean CDC |

## Performance & Architecture Trade-Offs
- **Bridge Hardware vs. Soft CPU**: Implementing the UART-to-SPI/I2C bridge in a compact 23-state FSM consumes under 1,000 LEs total (including all 3 serial controllers and FIFOs) and delivers deterministic microsecond-level turnaround latency without instruction memory overhead.
- **FWFT Register FIFO vs. BRAM FIFO**: At 16-byte depth, FWFT provides zero-bubble combinational reads for minimal area (256 memory bits); deeper streaming buffers (>256B) should transition to synchronous BRAM with a 1-entry skid register.
- **Split Open-Drain I2C Ports**: Exposing `scl_oe`/`sda_oe` avoids internal tri-states and maps directly to vendor `IOBUF`/`ALT_IOBUF` pad primitives.

## Repository Structure
```text
FPGA-Communication-Subsystem/
├── .github/workflows/ci.yml    # Automated lint, simulation & Yosys CI
├── constraints/
│   ├── cyclone4e.sdc           # Quartus TimeQuest constraints (50 MHz)
│   └── arty_a7.xdc             # Vivado constraints template (100 MHz)
├── docs/
│   ├── interview-guide.md      # Deep-dive architecture & 16 interview Q&As
│   ├── resume-bullets.md       # Evidence-backed resume bullets
│   └── waveform_bridge_demo.png
├── reports/                    # Actual Quartus Map/Fit/STA & Yosys reports
├── rtl/                        # Synthesizable SystemVerilog modules
├── scripts/
│   ├── synth_quartus.tcl       # Reproducible Quartus P&R + STA flow
│   ├── synth_vivado.tcl        # Reproducible Vivado flow
│   └── plot_waveform.py        # VCD-to-PNG waveform renderer
├── testbench/                  # Self-checking testbenches & sensor models
├── LICENSE
├── Makefile
└── README.md
```

## Installation & Reproduction
```bash
# Run lint + all self-checking simulations (requires iverilog, verilator)
make all

# Run Yosys synthesis stats
make yosys

# Run Intel Quartus Prime synthesis, place & route, and timing analysis
quartus_sh -t scripts/synth_quartus.tcl

# Regenerate waveform plot from VCD
python3 scripts/plot_waveform.py
```

## Known Limitations
- I2C master supports single-master bus ownership and clock stretching, but does not implement multi-master arbitration loss recovery.
- UART bridge frames do not yet include a CRC-8 checksum.
- Register interface uses polling (`STATUS` register) rather than a dedicated interrupt request (`irq`) line.

## Future Improvements
- Add multi-master I2C arbitration detection and bus-hang recovery (9-clock SCL recovery sequence).
- Wrap `comm_regfile` with an AXI4-Lite slave adapter for plug-and-play Zynq/MicroBlaze/NIOS II integration.
- Add CRC-8 frame integrity checking to `comm_cmd_bridge`.

## Skills Demonstrated
- Finite State Machine (FSM) design and hierarchical RTL partitioning
- Serial communication protocols (UART, SPI Modes 0–3, I2C open-drain + Repeated-START + clock stretching)
- Register-file design, FIFO buffering, and sticky error handling
- Self-checking verification, fault injection, and behavioral slave modeling
- FPGA synthesis, place-and-route, and static timing closure (Quartus TimeQuest)
