# TimeQuest SDC Timing Constraints — Intel Cyclone IV E (50 MHz system clock)
create_clock -name sys_clk -period 20.000 [get_ports {clk}]
derive_clock_uncertainty

# Asynchronous external serial inputs/outputs (false-path board I/O timing)
set_false_path -from [get_ports {rst_n uart_rx_pin spi_miso i2c_scl_i i2c_sda_i}]
set_false_path -to   [get_ports {uart_tx_pin spi_sclk spi_mosi spi_cs_n[*] i2c_scl_oe i2c_sda_oe}]
