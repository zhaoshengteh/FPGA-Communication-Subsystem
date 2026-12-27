# Technical Interview Guide — FPGA Communication Subsystem

## 1. Architecture Rationale & Design Philosophy
This subsystem was architected as a reusable, peripheral-grade RTL IP block mirroring real SoC / FPGA sensor-hub architectures:
- **Decoupled Protocol Engines (`uart_tx`, `uart_rx`, `spi_master`, `i2c_master`)**: Each serial protocol is isolated behind a clean valid/ready handshake so it can be reused standalone, driven by software via `comm_regfile`, or orchestrated autonomously in hardware via `comm_cmd_bridge`.
- **First-Word-Fall-Through (FWFT) FIFOs (`sync_fifo`)**: Eliminates the 1-cycle read-request-to-valid bubble when feeding the UART transmitter and command parser, simplifying downstream FSM control and preventing off-by-one byte loss.
- **Open-Drain I2C Modeling (`scl_oe`, `sda_oe`)**: Never drives logic `1` onto shared I2C lines; instead outputs explicit active-high output-enable controls so top-level FPGA IOBUF primitives (`IOBUF` in Xilinx, `ALT_IOBUF` in Intel) can implement true tri-state open-drain signaling with external pull-ups.

## 2. How Each Major Module Works
- **`uart_tx.sv`**: 5-state FSM (`ST_IDLE`, `ST_START`, `ST_DATA`, `ST_PARITY`, `ST_STOP`) using a parameterized 16-bit baud divider (`cfg_baud_div`). Supports 7/8 data bits, even/odd parity computed via reduction XOR, and 1 or 2 stop bits.
- **`uart_rx.sv`**: Passes asynchronous `rx` through a 2-FF synchronizer (`rx_meta -> rx_sync`) plus an edge-detect register (`rx_prev`). On a falling edge, waits half a bit period (`baud_half`) to validate the start bit (rejecting narrow glitches), then samples data, parity, and stop bits at exact bit centers (`baud_full`). Reports 1-cycle `err_frame` and `err_parity` strobes.
- **`spi_master.sv`**: Supports all 4 SPI modes (`CPOL`, `CPHA`) cleanly via a unified leading-edge / trailing-edge model. For `CPHA=0`, MOSI is placed on `CS` assertion, MISO is sampled on the leading edge, and MOSI shifts on the trailing edge. For `CPHA=1`, MOSI shifts on the leading edge and MISO is sampled on the trailing edge. `cmd_cs_hold` keeps `CS_N` asserted across multi-byte register transactions (`ST_HOLD`).
- **`i2c_master.sv`**: 4-phase quarter-bit FSM (`ST_BIT_0..3`, `ST_ACK_0..3`) generating compliant START, Repeated-START (`Sr`), 8-bit transfers, ACK/NACK, and STOP transitions with guaranteed setup/hold margins around SCL transitions. Synchronizes external `scl_i` and pauses in `ST_START_0`, `ST_BIT_1`, `ST_ACK_1`, and `ST_STOP_1` whenever a slave holds SCL low (clock stretching).
- **`comm_regfile.sv` & `comm_cmd_bridge.sv`**: `comm_regfile` exposes a 32-bit byte-addressed control/status register map with sticky error flags (cleared via write-1-to-clear pulse). When `CTRL[0]` (`bridge_en`) is set, `comm_cmd_bridge` parses binary UART frames (`0xAA CMD ARG...`), drives SPI/I2C transactions, and returns `[0x55 CMD STATUS DATA]`.

## 3. Key Engineering Decisions & Trade-Offs
| Decision | Chosen Approach | Alternative | Trade-Off |
|---|---|---|---|
| UART RX sampling | Midpoint sampling with start-bit verification | 16x oversampling with 3-point majority voting | Midpoint sampling works down to `baud_div=4` (fast sim + arbitrary integer clocks); 16x voting adds higher noise immunity on long cables at the cost of requiring `f_clk >= 16 * baud`. |
| FIFO read style | FWFT combinational head read | Registered 1-cycle latency read (BRAM) | FWFT simplifies bridge FSMs; for depths <= 32 bytes, register/LUTRAM implementation is small and fast. Deeper FIFOs (>256B) should use BRAM + skid buffer. |
| I2C bus interface | Split `_i` / `_oe` ports | `inout tri1` directly inside submodule | Split `_i`/`_oe` is strictly required by ASIC/FPGA synthesis guidelines (tri-state buffers must live only at the chip pad ring). |
| Control multiplexing | Static `cfg_bridge_en` mux | Arbiter sharing regfile & bridge | Simple, deterministic, zero-arbiter latency; host configures baud/SPI/I2C divisors first, then enables bridge mode. |

## 4. Verification Challenges & Bugs Fixed
- **Testbench delta-cycle sampling with FWFT FIFO**: During `tb_spi_i2c` verification, checking `f_rd_data` immediately on `@(posedge clk)` after asserting `f_rd_en` sampled the pre-NBA pointer value (causing a 1-entry lag). Fixed by advancing past the NBA update (`#1`) before sampling combinational FWFT outputs, confirming the RTL itself was bit-exact.
- **Repeated-START (`Sr`) I2C Read Sequencing**: When transitioning from register-address write to slave read without releasing the bus (`STOP`), `sda_oe` must be released while `scl_oe` is still low before releasing `scl_oe` high—otherwise a false STOP condition occurs. Resolved cleanly in `ST_WAIT_NEXT -> ST_START_0`.
- **Verilator `-Wall` cleanliness**: All widths, implicit truncations, and unused signals were audited to achieve zero warnings under `verilator --lint-only -Wall`.

## 5. Limitations & Future Improvements
- **Single-master I2C**: Multi-master bus arbitration (monitoring `sda_sync` during high output phases for arbitration loss) is not yet implemented.
- **No CRC/checksum on UART bridge frames**: Adding CRC-8 would harden the command protocol against noisy physical UART links.
- **Interrupt output (`irq`)**: Currently status is polled via `STATUS` register; adding a maskable IRQ output would reduce host CPU polling overhead.

## 6. Technical Interview Questions & Detailed Answers

1. **Why do you synchronize `uart_rx` with two flip-flops before using it in the FSM?**
   Because `uart_rx` is asynchronous to the FPGA system clock. Feeding an unsynchronized external signal directly into an FSM risks setup/hold violations (metastability) and different flip-flops seeing conflicting logic levels on the same clock edge, corrupting the FSM into an illegal state. Two series flip-flops exponentially reduce metastability failure probability (high MTBF).

2. **How much clock frequency mismatch can UART tolerate between transmitter and receiver?**
   For an 8N1 frame (10 bits total: 1 start + 8 data + 1 stop), sampling occurs at the center of each bit. The cumulative drift over 9.5 bit periods (from start falling edge to stop midpoint) must stay within ±0.5 bit periods, giving a theoretical maximum total clock error of `0.5 / 9.5 ≈ ±5.26%`, or roughly **±2.5% per side** (and ~±2% practically after accounting for sampling quantization and rise/fall asymmetry).

3. **How does SPI Mode 0 differ from Mode 3 in hardware?**
   In Mode 0 (`CPOL=0, CPHA=0`), SCLK idles low, data is sampled on the rising (leading) edge and shifted on the falling (trailing) edge, with the first bit driven when `CS_N` goes low. In Mode 3 (`CPOL=1, CPHA=1`), SCLK idles high, data is shifted on the falling (leading) edge and sampled on the rising (trailing) edge. Notice both sample on the rising edge, but their idle polarity and first-bit setup timing differ!

4. **Why must I2C use open-drain signaling instead of push-pull drivers?**
   Because multiple devices share SDA and SCL—both master and slave drive SDA (e.g., slave pulls SDA low for ACK or read data), and slaves can pull SCL low for clock stretching. Push-pull drivers would create destructive bus contention (VCC shorted to GND through opposing transistors). Open-drain + pull-up resistors implement safe wired-AND logic.

5. **What is I2C clock stretching and how does your `i2c_master` handle it?**
   A slow slave can hold SCL low after the master releases it to pause the bus while preparing data. In `i2c_master`, every state that releases SCL (`scl_oe <= 0`) waits until the synchronized bus feedback `scl_sync == 1` before incrementing its quarter-bit timer, naturally pausing without corrupting bit timing.

6. **How is an I2C Repeated-START (`Sr`) distinguished from a normal data transition?**
   Normally SDA only changes while SCL is LOW. A falling edge on SDA while SCL is HIGH signals START / Repeated-START; a rising edge on SDA while SCL is HIGH signals STOP. Repeated-START lets the master switch from write mode (setting the sensor register pointer) to read mode without releasing bus ownership.

7. **Why do you use `(ADDR_W + 1)` bits for FIFO write and read pointers?**
   Using an extra MSB wrap bit cleanly distinguishes `full` from `empty` when the lower address bits match: `empty` is `wr_ptr == rd_ptr`, while `full` is `wr_ptr[MSB] != rd_ptr[MSB]` with equal lower address bits. It utilizes 100% of the FIFO capacity (all `2^N` entries) without sacrificing one slot.

8. **What happens if your FIFO receives simultaneous `wr_en` and `rd_en` when full or empty?**
   In `sync_fifo`, `do_wr = wr_en && !full` and `do_rd = rd_en && !empty`. When full, an attempted write is rejected (setting sticky `overflow_err`) while the read still pops cleanly, preserving data integrity without corrupting unread entries.

9. **Why are sticky error flags (`err_uart_frame`, `err_i2c_nack`, `overflow_err`) latched in `comm_regfile` instead of just wiring the 1-cycle pulses directly to the STATUS register?**
   A host CPU or test harness polls registers much slower than the 50 MHz clock. A 1-cycle pulse would almost always be missed by software. Latching errors until software explicitly writes 1 to `CTRL[1]` (`clr_errors`) guarantees zero missed fault events.

10. **How does `uart_rx` prevent a brief noise spike on RX from triggering a false byte reception?**
    After detecting a falling edge, `ST_START` waits half a bit period (`baud_half`) and re-samples `rx_sync`. If the line has returned high, it classifies the event as a glitch and immediately returns to `ST_IDLE`.

11. **Why did you parameterize `DEFAULT_BAUD_DIV` AND also provide a runtime `cfg_baud_div` input?**
    Parameterizing the default sets clean power-on reset behavior (e.g., 115200 baud at 50 MHz), while runtime configuration allows switching baud rates dynamically via register writes—and enables small divisors (like 16) in simulation for fast regression without modifying RTL.

12. **What is the difference between `always_ff` and `always_comb` in SystemVerilog, and why use them over Verilog `always @(*)`?**
    `always_ff` explicitly declares sequential flip-flop intent and lets lint/synthesis tools catch accidental combinational feedback or missing reset assignments. `always_comb` automatically infers the full sensitivity list (including signals inside called functions), executes at time 0, and flags unintended latches immediately.

13. **What causes an unintended latch in an FSM, and how did you prevent latches here?**
    Latches occur in combinational `always_comb` blocks when an output is not assigned on every possible branch (e.g., missing `else` or `default`). In this design, all FSM outputs are registered inside `always_ff` with explicit reset values and default pulse deassertions at the top of the clock block, making combinational latches structurally impossible.

14. **Why did you set `set_false_path` on external UART/SPI/I2C pins in the SDC constraints?**
    UART RX and I2C inputs are asynchronous to `sys_clk` (synchronized internally via 2-FFs), and low-speed serial outputs (115 kbps UART, 100–400 kHz I2C, MHz-range SPI) have multi-cycle setup/hold margins defined by the protocol clock divider rather than single-cycle 50 MHz system timing. Constraining them as single-cycle I/O paths would generate meaningless false timing violations.

15. **How would you adapt `comm_subsystem_top` if the UART and SPI peripherals needed to run on separate clock domains?**
    Replace the synchronous TX/RX FIFOs with Gray-code asynchronous FIFOs (as built in Project 5, `FPGA-CDC-Verification`), synchronize static configuration registers (or handshake config updates across domains), and constrain inter-clock paths with `set_max_delay -datapath_only` / `set_clock_groups`.

16. **How did you verify that `comm_cmd_bridge` handles invalid commands and missing I2C slaves cleanly?**
    `tb_comm_subsystem` sends an I2C write targeting unpopulated address `0x50` and verifies both that the UART response returns `STATUS = 0x01 (STAT_NACK)` AND that `STATUS[10]` latches in `comm_regfile` and clears on `CTRL[1]`. It also sends opcode `0xEE` and checks for `STATUS = 0x02 (STAT_BAD_CMD)` without hanging the FSM.
