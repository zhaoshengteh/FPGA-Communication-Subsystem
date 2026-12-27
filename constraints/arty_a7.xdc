# AMD Vivado XDC Constraints — Arty A7-35T (100 MHz clock)
create_clock -period 10.000 -name sys_clk [get_ports clk]
set_false_path -from [get_ports {rst_n uart_rx_pin spi_miso i2c_scl_i i2c_sda_i}]
set_false_path -to   [get_ports {uart_tx_pin spi_sclk spi_mosi spi_cs_n[*] i2c_scl_oe i2c_sda_oe}]
