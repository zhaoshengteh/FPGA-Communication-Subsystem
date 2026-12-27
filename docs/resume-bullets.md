# Resume Bullet Points — FPGA Communication Subsystem

- Designed and verified a synthesizable multi-protocol FPGA communication subsystem in SystemVerilog integrating configurable UART (7/8-bit, even/odd parity), 4-mode SPI master, open-drain I2C master (Repeated-START and clock stretching), FWFT FIFOs, and an autonomous UART-to-SPI/I2C sensor bridge.
- Built a self-checking SystemVerilog verification suite (122 passing checks across unit and end-to-end sensor testbenches) covering randomized payloads, parity/framing error injection, start-bit glitch rejection, I2C NACK fault handling, and Verilator `-Wall` lint with zero warnings.
- Synthesized, placed, and timing-closed the subsystem in Intel Quartus Prime 18.1 targeting Cyclone IV E (`EP4CE115F29C7`), achieving 99.36 MHz restricted Fmax (+9.936 ns setup slack at 50 MHz) in 983 logic elements (<1% utilization) and 604 registers.
