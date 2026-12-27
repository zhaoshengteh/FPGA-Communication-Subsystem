IVERILOG  ?= iverilog
VVP       ?= vvp
VERILATOR ?= verilator
YOSYS     ?= yosys

RTL_SRCS = rtl/sync_fifo.sv rtl/uart_tx.sv rtl/uart_rx.sv rtl/spi_master.sv \
           rtl/i2c_master.sv rtl/comm_regfile.sv rtl/comm_cmd_bridge.sv rtl/comm_subsystem_top.sv

.PHONY: all sim lint yosys clean

all: lint sim

sim:
	mkdir -p results
	$(IVERILOG) -g2012 -Wall -o results/tb_uart.vvp rtl/uart_tx.sv rtl/uart_rx.sv testbench/tb_uart.sv
	$(VVP) results/tb_uart.vvp
	$(IVERILOG) -g2012 -Wall -o results/tb_spi_i2c.vvp rtl/sync_fifo.sv rtl/spi_master.sv rtl/i2c_master.sv testbench/sim_spi_sensor.sv testbench/sim_i2c_sensor.sv testbench/tb_spi_i2c.sv
	$(VVP) results/tb_spi_i2c.vvp
	$(IVERILOG) -g2012 -Wall -o results/tb_comm_subsystem.vvp $(RTL_SRCS) testbench/sim_spi_sensor.sv testbench/sim_i2c_sensor.sv testbench/tb_comm_subsystem.sv
	$(VVP) results/tb_comm_subsystem.vvp

lint:
	$(VERILATOR) --lint-only -Wall --top-module comm_subsystem_top $(RTL_SRCS)

yosys:
	mkdir -p reports
	$(YOSYS) -p "read_verilog -sv $(RTL_SRCS); synth -top comm_subsystem_top; stat" | tee reports/yosys_stat.rpt

clean:
	rm -rf results/*.vvp results/*.vcd build_quartus
