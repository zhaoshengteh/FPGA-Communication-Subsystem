// =============================================================================
// Module: comm_subsystem_top
// Description: Top-level integrated FPGA Communication Subsystem combining
//              UART (TX/RX with FIFOs), SPI Master, I2C Master, Register File,
//              and Hardware UART-to-SPI/I2C Sensor Command Bridge.
// =============================================================================
`timescale 1ns / 1ps

module comm_subsystem_top #(
    parameter int FIFO_DEPTH        = 16,
    parameter int DEFAULT_UART_BAUD = 434,
    parameter int DEFAULT_SPI_DIV   = 4,
    parameter int DEFAULT_I2C_DIV   = 25
) (
    input  logic        clk,
    input  logic        rst_n,

    // Register control interface
    input  logic        reg_wr_en,
    input  logic        reg_rd_en,
    input  logic [7:0]  reg_addr,
    input  logic [31:0] reg_wdata,
    output logic [31:0] reg_rdata,

    // UART pins
    input  logic        uart_rx_pin,
    output logic        uart_tx_pin,

    // SPI Master pins
    output logic        spi_sclk,
    output logic        spi_mosi,
    input  logic        spi_miso,
    output logic [1:0]  spi_cs_n,

    // I2C Master open-drain pins
    input  logic        i2c_scl_i,
    output logic        i2c_scl_oe,
    input  logic        i2c_sda_i,
    output logic        i2c_sda_oe
);
    localparam int CNT_W = $clog2(FIFO_DEPTH) + 1;

    // Config & control signals
    logic        cfg_bridge_en;
    logic        clr_err_pulse;
    logic [15:0] uart_baud_div;
    logic        uart_data_7bit, uart_parity_en, uart_parity_odd, uart_two_stop;
    logic [15:0] spi_clk_div;
    logic        spi_cpol, spi_cpha, spi_cs_sel;
    logic [15:0] i2c_clk_div;

    // Register-driven paths
    logic        reg_uart_tx_push, reg_uart_rx_pop;
    logic [7:0]  reg_uart_tx_data;
    logic        reg_spi_cmd_valid, reg_spi_cs_hold;
    logic [7:0]  reg_spi_tx_data;
    logic        reg_i2c_cmd_valid, reg_i2c_start, reg_i2c_stop, reg_i2c_read, reg_i2c_ack_out;
    logic [7:0]  reg_i2c_cmd_data;

    // Bridge-driven paths
    logic        br_uart_tx_push, br_uart_rx_pop;
    logic [7:0]  br_uart_tx_data;
    logic        br_spi_cmd_valid, br_spi_cs_hold;
    logic [7:0]  br_spi_tx_data;
    logic        br_i2c_cmd_valid, br_i2c_start, br_i2c_stop, br_i2c_read, br_i2c_ack_out;
    logic [7:0]  br_i2c_cmd_data;
    logic        bridge_busy;

    // UART FIFO & core signals
    logic             uart_tx_full, uart_tx_empty, uart_tx_ovf, uart_tx_udf;
    /* verilator lint_off UNUSEDSIGNAL */
    logic             uart_rx_full, uart_rx_empty, uart_rx_ovf, uart_rx_udf;
    logic [7:0]       uart_tx_fifo_rdata, uart_rx_fifo_rdata;
    logic [CNT_W-1:0] uart_tx_cnt, uart_rx_cnt;
    logic             uart_tx_ready, uart_tx_busy;
    logic             uart_rx_valid, uart_rx_busy, err_uart_frame, err_uart_parity;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [7:0]       uart_rx_byte;

    // SPI & I2C core signals
    logic       spi_cmd_ready, spi_rx_valid, spi_busy;
    logic [7:0] spi_rx_data;
    logic       i2c_cmd_ready, i2c_rx_valid, i2c_err_nack, i2c_busy;
    logic [7:0] i2c_rx_data;

    // Mux between register interface and autonomous command bridge
    wire       tx_fifo_wr_en   = cfg_bridge_en ? br_uart_tx_push : reg_uart_tx_push;
    wire [7:0] tx_fifo_wr_data = cfg_bridge_en ? br_uart_tx_data : reg_uart_tx_data;
    wire       rx_fifo_rd_en   = cfg_bridge_en ? br_uart_rx_pop  : reg_uart_rx_pop;

    wire       spi_mux_valid   = cfg_bridge_en ? br_spi_cmd_valid : reg_spi_cmd_valid;
    wire       spi_mux_cs_hold = cfg_bridge_en ? br_spi_cs_hold   : reg_spi_cs_hold;
    wire [7:0] spi_mux_tx_data = cfg_bridge_en ? br_spi_tx_data   : reg_spi_tx_data;

    wire       i2c_mux_valid   = cfg_bridge_en ? br_i2c_cmd_valid : reg_i2c_cmd_valid;
    wire       i2c_mux_start   = cfg_bridge_en ? br_i2c_start     : reg_i2c_start;
    wire       i2c_mux_stop    = cfg_bridge_en ? br_i2c_stop      : reg_i2c_stop;
    wire       i2c_mux_read    = cfg_bridge_en ? br_i2c_read      : reg_i2c_read;
    wire       i2c_mux_ack_out = cfg_bridge_en ? br_i2c_ack_out   : reg_i2c_ack_out;
    wire [7:0] i2c_mux_data    = cfg_bridge_en ? br_i2c_cmd_data  : reg_i2c_cmd_data;

    // Register File
    comm_regfile #(
        .DEFAULT_UART_BAUD (DEFAULT_UART_BAUD),
        .DEFAULT_SPI_DIV   (DEFAULT_SPI_DIV),
        .DEFAULT_I2C_DIV   (DEFAULT_I2C_DIV)
    ) u_regfile (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .reg_wr_en             (reg_wr_en),
        .reg_rd_en             (reg_rd_en),
        .reg_addr              (reg_addr),
        .reg_wdata             (reg_wdata),
        .reg_rdata             (reg_rdata),
        .cfg_bridge_en         (cfg_bridge_en),
        .clr_err_pulse         (clr_err_pulse),
        .uart_baud_div         (uart_baud_div),
        .uart_data_7bit        (uart_data_7bit),
        .uart_parity_en        (uart_parity_en),
        .uart_parity_odd       (uart_parity_odd),
        .uart_two_stop         (uart_two_stop),
        .reg_uart_tx_push      (reg_uart_tx_push),
        .reg_uart_tx_data      (reg_uart_tx_data),
        .reg_uart_rx_pop       (reg_uart_rx_pop),
        .uart_rx_fifo_data     (uart_rx_fifo_rdata),
        .uart_tx_full          (uart_tx_full),
        .uart_rx_empty         (uart_rx_empty),
        .uart_tx_count         ({{(8-CNT_W){1'b0}}, uart_tx_cnt}),
        .uart_rx_count         ({{(8-CNT_W){1'b0}}, uart_rx_cnt}),
        .spi_clk_div           (spi_clk_div),
        .spi_cpol              (spi_cpol),
        .spi_cpha              (spi_cpha),
        .spi_cs_sel            (spi_cs_sel),
        .reg_spi_cmd_valid     (reg_spi_cmd_valid),
        .reg_spi_cs_hold       (reg_spi_cs_hold),
        .reg_spi_tx_data       (reg_spi_tx_data),
        .spi_busy              (spi_busy),
        .spi_rx_valid          (spi_rx_valid),
        .spi_rx_data           (spi_rx_data),
        .i2c_clk_div           (i2c_clk_div),
        .reg_i2c_cmd_valid     (reg_i2c_cmd_valid),
        .reg_i2c_start         (reg_i2c_start),
        .reg_i2c_stop          (reg_i2c_stop),
        .reg_i2c_read          (reg_i2c_read),
        .reg_i2c_ack_out       (reg_i2c_ack_out),
        .reg_i2c_cmd_data      (reg_i2c_cmd_data),
        .i2c_busy              (i2c_busy),
        .i2c_rx_valid          (i2c_rx_valid),
        .i2c_rx_data           (i2c_rx_data),
        .bridge_busy           (bridge_busy),
        .err_uart_frame_pulse  (err_uart_frame),
        .err_uart_parity_pulse (err_uart_parity),
        .err_i2c_nack_pulse    (i2c_err_nack),
        .err_fifo_ovf          (uart_tx_ovf || uart_rx_ovf),
        .err_fifo_udf          (uart_tx_udf || uart_rx_udf)
    );

    // UART TX FIFO
    wire uart_tx_fire = !uart_tx_empty && uart_tx_ready;

    /* verilator lint_off PINCONNECTEMPTY */
    sync_fifo #(
        .DATA_WIDTH (8),
        .DEPTH      (FIFO_DEPTH)
    ) u_uart_tx_fifo (
        .clk           (clk),
        .rst_n         (rst_n),
        .clr_err       (clr_err_pulse),
        .wr_en         (tx_fifo_wr_en),
        .wr_data       (tx_fifo_wr_data),
        .full          (uart_tx_full),
        .almost_full   (),
        .rd_en         (uart_tx_fire),
        .rd_data       (uart_tx_fifo_rdata),
        .empty         (uart_tx_empty),
        .almost_empty  (),
        .count         (uart_tx_cnt),
        .overflow_err  (uart_tx_ovf),
        .underflow_err (uart_tx_udf)
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // UART TX
    uart_tx #(
        .DEFAULT_BAUD_DIV (DEFAULT_UART_BAUD)
    ) u_uart_tx (
        .clk            (clk),
        .rst_n          (rst_n),
        .cfg_baud_div   (uart_baud_div),
        .cfg_data_7bit  (uart_data_7bit),
        .cfg_parity_en  (uart_parity_en),
        .cfg_parity_odd (uart_parity_odd),
        .cfg_two_stop   (uart_two_stop),
        .tx_valid       (uart_tx_fire),
        .tx_data        (uart_tx_fifo_rdata),
        .tx_ready       (uart_tx_ready),
        .tx_busy        (uart_tx_busy),
        .tx             (uart_tx_pin)
    );

    // UART RX
    uart_rx #(
        .DEFAULT_BAUD_DIV (DEFAULT_UART_BAUD)
    ) u_uart_rx (
        .clk            (clk),
        .rst_n          (rst_n),
        .cfg_baud_div   (uart_baud_div),
        .cfg_data_7bit  (uart_data_7bit),
        .cfg_parity_en  (uart_parity_en),
        .cfg_parity_odd (uart_parity_odd),
        .rx             (uart_rx_pin),
        .rx_valid       (uart_rx_valid),
        .rx_data        (uart_rx_byte),
        .err_frame      (err_uart_frame),
        .err_parity     (err_uart_parity),
        .rx_busy        (uart_rx_busy)
    );

    // UART RX FIFO
    /* verilator lint_off PINCONNECTEMPTY */
    sync_fifo #(
        .DATA_WIDTH (8),
        .DEPTH      (FIFO_DEPTH)
    ) u_uart_rx_fifo (
        .clk           (clk),
        .rst_n         (rst_n),
        .clr_err       (clr_err_pulse),
        .wr_en         (uart_rx_valid),
        .wr_data       (uart_rx_byte),
        .full          (uart_rx_full),
        .almost_full   (),
        .rd_en         (rx_fifo_rd_en),
        .rd_data       (uart_rx_fifo_rdata),
        .empty         (uart_rx_empty),
        .almost_empty  (),
        .count         (uart_rx_cnt),
        .overflow_err  (uart_rx_ovf),
        .underflow_err (uart_rx_udf)
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // SPI Master
    spi_master #(
        .NUM_CS (2)
    ) u_spi_master (
        .clk         (clk),
        .rst_n       (rst_n),
        .cfg_clk_div (spi_clk_div),
        .cfg_cpol    (spi_cpol),
        .cfg_cpha    (spi_cpha),
        .cfg_cs_sel  (spi_cs_sel),
        .cmd_valid   (spi_mux_valid),
        .cmd_cs_hold (spi_mux_cs_hold),
        .tx_data     (spi_mux_tx_data),
        .cmd_ready   (spi_cmd_ready),
        .rx_valid    (spi_rx_valid),
        .rx_data     (spi_rx_data),
        .busy        (spi_busy),
        .spi_sclk    (spi_sclk),
        .spi_mosi    (spi_mosi),
        .spi_miso    (spi_miso),
        .spi_cs_n    (spi_cs_n)
    );

    // I2C Master
    i2c_master u_i2c_master (
        .clk         (clk),
        .rst_n       (rst_n),
        .cfg_clk_div (i2c_clk_div),
        .cmd_valid   (i2c_mux_valid),
        .cmd_start   (i2c_mux_start),
        .cmd_stop    (i2c_mux_stop),
        .cmd_read    (i2c_mux_read),
        .cmd_ack_out (i2c_mux_ack_out),
        .cmd_data    (i2c_mux_data),
        .cmd_ready   (i2c_cmd_ready),
        .rx_valid    (i2c_rx_valid),
        .rx_data     (i2c_rx_data),
        .err_nack    (i2c_err_nack),
        .busy        (i2c_busy),
        .scl_i       (i2c_scl_i),
        .scl_oe      (i2c_scl_oe),
        .sda_i       (i2c_sda_i),
        .sda_oe      (i2c_sda_oe)
    );

    // Hardware UART-to-SPI/I2C Command Bridge
    comm_cmd_bridge u_cmd_bridge (
        .clk           (clk),
        .rst_n         (rst_n),
        .enable        (cfg_bridge_en),
        .uart_rx_empty (uart_rx_empty),
        .uart_rx_data  (uart_rx_fifo_rdata),
        .uart_rx_pop   (br_uart_rx_pop),
        .uart_tx_full  (uart_tx_full),
        .uart_tx_push  (br_uart_tx_push),
        .uart_tx_data  (br_uart_tx_data),
        .spi_cmd_ready (spi_cmd_ready),
        .spi_cmd_valid (br_spi_cmd_valid),
        .spi_cs_hold   (br_spi_cs_hold),
        .spi_tx_data   (br_spi_tx_data),
        .spi_rx_valid  (spi_rx_valid),
        .spi_rx_data   (spi_rx_data),
        .i2c_cmd_ready (i2c_cmd_ready),
        .i2c_cmd_valid (br_i2c_cmd_valid),
        .i2c_start     (br_i2c_start),
        .i2c_stop      (br_i2c_stop),
        .i2c_read      (br_i2c_read),
        .i2c_ack_out   (br_i2c_ack_out),
        .i2c_cmd_data  (br_i2c_cmd_data),
        .i2c_rx_valid  (i2c_rx_valid),
        .i2c_rx_data   (i2c_rx_data),
        .i2c_err_nack  (i2c_err_nack),
        .i2c_busy      (i2c_busy),
        .busy          (bridge_busy)
    );

endmodule
