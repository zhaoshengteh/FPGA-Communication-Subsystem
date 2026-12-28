// =============================================================================
// Module: comm_regfile
// Description: Register-based control and status interface for the FPGA
//              Communication Subsystem (UART, SPI, I2C, FIFOs, Command Bridge).
//
// Register Map (byte-addressed, 32-bit aligned):
//   0x00 CTRL       : [0] bridge_en, [1] clr_errors (W1P), [2] soft_rst_fifos (W1P)
//   0x04 STATUS     : [0] uart_tx_full, [1] uart_rx_empty, [2] spi_busy, [3] i2c_busy,
//                     [4] bridge_busy, [8] err_uart_frame, [9] err_uart_parity,
//                     [10] err_i2c_nack, [11] err_fifo_ovf, [12] err_fifo_udf
//   0x08 UART_CFG   : [15:0] baud_div, [16] data_7bit, [17] parity_en,
//                     [18] parity_odd, [19] two_stop
//   0x0C UART_DATA  : Write pushes to UART TX FIFO; Read pops from UART RX FIFO
//   0x10 SPI_CFG    : [15:0] clk_div, [16] cpol, [17] cpha, [18] cs_sel
//   0x14 SPI_CMD    : Write: [7:0] tx_byte, [8] cs_hold -> triggers SPI transfer
//   0x18 SPI_RXDATA : [7:0] last received SPI byte, [8] rx_valid_latched
//   0x1C I2C_CFG    : [15:0] clk_div (quarter-SCL period)
//   0x20 I2C_CMD    : Write: [7:0] data, [8] start, [9] stop, [10] read, [11] ack_out
//   0x24 I2C_RXDATA : [7:0] last received I2C byte, [8] rx_valid_latched
//   0x28 FIFO_STAT  : [7:0] uart_tx_count, [15:8] uart_rx_count
// =============================================================================
`timescale 1ns / 1ps

module comm_regfile #(
    parameter int DEFAULT_UART_BAUD = 434,
    parameter int DEFAULT_SPI_DIV   = 4,
    parameter int DEFAULT_I2C_DIV   = 25
) (
    input  logic        clk,
    input  logic        rst_n,

    // Register bus interface
    input  logic        reg_wr_en,
    input  logic        reg_rd_en,
    input  logic [7:0]  reg_addr,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [31:0] reg_wdata,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic [31:0] reg_rdata,

    // Control outputs
    output logic        cfg_bridge_en,
    output logic        clr_err_pulse,

    // UART config & register-mode FIFO access
    output logic [15:0] uart_baud_div,
    output logic        uart_data_7bit,
    output logic        uart_parity_en,
    output logic        uart_parity_odd,
    output logic        uart_two_stop,
    output logic        reg_uart_tx_push,
    output logic [7:0]  reg_uart_tx_data,
    output logic        reg_uart_rx_pop,
    input  logic [7:0]  uart_rx_fifo_data,
    input  logic        uart_tx_full,
    input  logic        uart_rx_empty,
    input  logic [7:0]  uart_tx_count,
    input  logic [7:0]  uart_rx_count,

    // SPI config & register-mode command interface
    output logic [15:0] spi_clk_div,
    output logic        spi_cpol,
    output logic        spi_cpha,
    output logic        spi_cs_sel,
    output logic        reg_spi_cmd_valid,
    output logic        reg_spi_cs_hold,
    output logic [7:0]  reg_spi_tx_data,
    input  logic        spi_busy,
    input  logic        spi_rx_valid,
    input  logic [7:0]  spi_rx_data,

    // I2C config & register-mode command interface
    output logic [15:0] i2c_clk_div,
    output logic        reg_i2c_cmd_valid,
    output logic        reg_i2c_start,
    output logic        reg_i2c_stop,
    output logic        reg_i2c_read,
    output logic        reg_i2c_ack_out,
    output logic [7:0]  reg_i2c_cmd_data,
    input  logic        i2c_busy,
    input  logic        i2c_rx_valid,
    input  logic [7:0]  i2c_rx_data,

    // Status & sticky error inputs
    input  logic        bridge_busy,
    input  logic        err_uart_frame_pulse,
    input  logic        err_uart_parity_pulse,
    input  logic        err_i2c_nack_pulse,
    input  logic        err_fifo_ovf,
    input  logic        err_fifo_udf
);
    logic       err_uart_frame_lat;
    logic       err_uart_parity_lat;
    logic       err_i2c_nack_lat;
    logic [7:0] spi_rx_lat;
    logic       spi_rx_flag;
    logic [7:0] i2c_rx_lat;
    logic       i2c_rx_flag;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_bridge_en      <= 1'b0;
            clr_err_pulse      <= 1'b0;
            uart_baud_div      <= DEFAULT_UART_BAUD[15:0];
            uart_data_7bit     <= 1'b0;
            uart_parity_en     <= 1'b0;
            uart_parity_odd    <= 1'b0;
            uart_two_stop      <= 1'b0;
            reg_uart_tx_push   <= 1'b0;
            reg_uart_tx_data   <= 8'd0;
            reg_uart_rx_pop    <= 1'b0;
            spi_clk_div        <= DEFAULT_SPI_DIV[15:0];
            spi_cpol           <= 1'b0;
            spi_cpha           <= 1'b0;
            spi_cs_sel         <= 1'b0;
            reg_spi_cmd_valid  <= 1'b0;
            reg_spi_cs_hold    <= 1'b0;
            reg_spi_tx_data    <= 8'd0;
            i2c_clk_div        <= DEFAULT_I2C_DIV[15:0];
            reg_i2c_cmd_valid  <= 1'b0;
            reg_i2c_start      <= 1'b0;
            reg_i2c_stop       <= 1'b0;
            reg_i2c_read       <= 1'b0;
            reg_i2c_ack_out    <= 1'b0;
            reg_i2c_cmd_data   <= 8'd0;
            err_uart_frame_lat <= 1'b0;
            err_uart_parity_lat<= 1'b0;
            err_i2c_nack_lat   <= 1'b0;
            spi_rx_lat         <= 8'd0;
            spi_rx_flag        <= 1'b0;
            i2c_rx_lat         <= 8'd0;
            i2c_rx_flag        <= 1'b0;
            reg_rdata          <= 32'd0;
        end else begin
            // Default single-cycle pulses low
            clr_err_pulse     <= 1'b0;
            reg_uart_tx_push  <= 1'b0;
            reg_uart_rx_pop   <= 1'b0;
            reg_spi_cmd_valid <= 1'b0;
            reg_i2c_cmd_valid <= 1'b0;

            // Latch sticky errors
            if (err_uart_frame_pulse)  err_uart_frame_lat  <= 1'b1;
            if (err_uart_parity_pulse) err_uart_parity_lat <= 1'b1;
            if (err_i2c_nack_pulse)    err_i2c_nack_lat    <= 1'b1;

            // Latch peripheral RX bytes
            if (spi_rx_valid) begin
                spi_rx_lat  <= spi_rx_data;
                spi_rx_flag <= 1'b1;
            end
            if (i2c_rx_valid) begin
                i2c_rx_lat  <= i2c_rx_data;
                i2c_rx_flag <= 1'b1;
            end

            // Register writes
            if (reg_wr_en) begin
                case (reg_addr)
                    8'h00: begin
                        cfg_bridge_en <= reg_wdata[0];
                        if (reg_wdata[1]) begin
                            clr_err_pulse       <= 1'b1;
                            err_uart_frame_lat  <= 1'b0;
                            err_uart_parity_lat <= 1'b0;
                            err_i2c_nack_lat    <= 1'b0;
                        end
                    end
                    8'h08: begin
                        uart_baud_div   <= reg_wdata[15:0];
                        uart_data_7bit  <= reg_wdata[16];
                        uart_parity_en  <= reg_wdata[17];
                        uart_parity_odd <= reg_wdata[18];
                        uart_two_stop   <= reg_wdata[19];
                    end
                    8'h0C: begin
                        reg_uart_tx_push <= 1'b1;
                        reg_uart_tx_data <= reg_wdata[7:0];
                    end
                    8'h10: begin
                        spi_clk_div <= reg_wdata[15:0];
                        spi_cpol    <= reg_wdata[16];
                        spi_cpha    <= reg_wdata[17];
                        spi_cs_sel  <= reg_wdata[18];
                    end
                    8'h14: begin
                        reg_spi_cmd_valid <= 1'b1;
                        reg_spi_tx_data   <= reg_wdata[7:0];
                        reg_spi_cs_hold   <= reg_wdata[8];
                    end
                    8'h1C: begin
                        i2c_clk_div <= reg_wdata[15:0];
                    end
                    8'h20: begin
                        reg_i2c_cmd_valid <= 1'b1;
                        reg_i2c_cmd_data  <= reg_wdata[7:0];
                        reg_i2c_start     <= reg_wdata[8];
                        reg_i2c_stop      <= reg_wdata[9];
                        reg_i2c_read      <= reg_wdata[10];
                        reg_i2c_ack_out   <= reg_wdata[11];
                    end
                    default: ;
                endcase
            end

            // Register reads
            if (reg_rd_en) begin
                case (reg_addr)
                    8'h00: reg_rdata <= {31'd0, cfg_bridge_en};
                    8'h04: reg_rdata <= {
                        19'd0,
                        err_fifo_udf,
                        err_fifo_ovf,
                        err_i2c_nack_lat,
                        err_uart_parity_lat,
                        err_uart_frame_lat,
                        3'd0,
                        bridge_busy,
                        i2c_busy,
                        spi_busy,
                        uart_rx_empty,
                        uart_tx_full
                    };
                    8'h08: reg_rdata <= {
                        12'd0, uart_two_stop, uart_parity_odd,
                        uart_parity_en, uart_data_7bit, uart_baud_div
                    };
                    8'h0C: begin
                        reg_rdata       <= {24'd0, uart_rx_fifo_data};
                        reg_uart_rx_pop <= !uart_rx_empty;
                    end
                    8'h10: reg_rdata <= {13'd0, spi_cs_sel, spi_cpha, spi_cpol, spi_clk_div};
                    8'h18: begin
                        reg_rdata   <= {23'd0, spi_rx_flag, spi_rx_lat};
                        spi_rx_flag <= 1'b0;
                    end
                    8'h1C: reg_rdata <= {16'd0, i2c_clk_div};
                    8'h24: begin
                        reg_rdata   <= {23'd0, i2c_rx_flag, i2c_rx_lat};
                        i2c_rx_flag <= 1'b0;
                    end
                    8'h28: reg_rdata <= {16'd0, uart_rx_count, uart_tx_count};
                    default: reg_rdata <= 32'hDEAD_BEEF;
                endcase
            end
        end
    end

endmodule
