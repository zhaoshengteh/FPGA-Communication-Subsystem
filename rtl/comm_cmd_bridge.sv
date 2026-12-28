// =============================================================================
// Module: comm_cmd_bridge
// Description: Hardware UART-to-SPI/I2C Command Bridge FSM.
//              Parses binary command frames arriving on UART RX FIFO, executes
//              SPI or I2C sensor transactions, and returns structured response
//              frames on UART TX FIFO.
//
// Command Frame Format (Host -> FPGA via UART):
//   [0xAA] [CMD] [ARG0] [ARG1] [ARG2 (optional)]
//     CMD = 0x01 (SPI_WRITE): [0xAA][0x01][REG_ADDR][DATA]
//                             Sends {1'b1, REG_ADDR[6:0]} then DATA with CS held.
//     CMD = 0x02 (SPI_READ) : [0xAA][0x02][REG_ADDR]
//                             Sends {1'b0, REG_ADDR[6:0]} then 0x00, returns read byte.
//     CMD = 0x03 (I2C_WRITE): [0xAA][0x03][DEV_ADDR_7B][REG_ADDR][DATA]
//                             START -> {DEV,W} -> REG -> DATA -> STOP.
//     CMD = 0x04 (I2C_READ) : [0xAA][0x04][DEV_ADDR_7B][REG_ADDR]
//                             START -> {DEV,W} -> REG -> Sr -> {DEV,R} -> READ(NACK) -> STOP.
//     CMD = 0x05 (PING)     : [0xAA][0x05][ECHO_BYTE]
//                             Returns ECHO_BYTE immediately.
//
// Response Frame Format (FPGA -> Host via UART):
//   [0x55] [CMD] [STATUS] [DATA]
//     STATUS = 0x00 (OK), 0x01 (I2C NACK ERROR), 0x02 (UNKNOWN CMD)
// =============================================================================
`timescale 1ns / 1ps

module comm_cmd_bridge (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       enable,

    // UART RX FIFO interface (FWFT)
    input  logic       uart_rx_empty,
    input  logic [7:0] uart_rx_data,
    output logic       uart_rx_pop,

    // UART TX FIFO interface
    input  logic       uart_tx_full,
    output logic       uart_tx_push,
    output logic [7:0] uart_tx_data,

    // SPI Master command interface
    input  logic       spi_cmd_ready,
    output logic       spi_cmd_valid,
    output logic       spi_cs_hold,
    output logic [7:0] spi_tx_data,
    input  logic       spi_rx_valid,
    input  logic [7:0] spi_rx_data,

    // I2C Master command interface
    input  logic       i2c_cmd_ready,
    output logic       i2c_cmd_valid,
    output logic       i2c_start,
    output logic       i2c_stop,
    output logic       i2c_read,
    output logic       i2c_ack_out,
    output logic [7:0] i2c_cmd_data,
    input  logic       i2c_rx_valid,
    input  logic [7:0] i2c_rx_data,
    input  logic       i2c_err_nack,
    input  logic       i2c_busy,

    output logic       busy
);
    localparam logic [7:0] SOF_CMD  = 8'hAA;
    localparam logic [7:0] SOF_RESP = 8'h55;

    localparam logic [7:0] CMD_SPI_WR = 8'h01;
    localparam logic [7:0] CMD_SPI_RD = 8'h02;
    localparam logic [7:0] CMD_I2C_WR = 8'h03;
    localparam logic [7:0] CMD_I2C_RD = 8'h04;
    localparam logic [7:0] CMD_PING   = 8'h05;

    localparam logic [7:0] STAT_OK      = 8'h00;
    localparam logic [7:0] STAT_NACK    = 8'h01;
    localparam logic [7:0] STAT_BAD_CMD = 8'h02;

    typedef enum logic [4:0] {
        ST_IDLE        = 5'd0,
        ST_GET_CMD     = 5'd1,
        ST_GET_ARG0    = 5'd2,
        ST_GET_ARG1    = 5'd3,
        ST_GET_ARG2    = 5'd4,
        // SPI execution
        ST_SPI_B0      = 5'd5,
        ST_SPI_B0_WAIT = 5'd6,
        ST_SPI_B1      = 5'd7,
        ST_SPI_B1_WAIT = 5'd8,
        // I2C execution
        ST_I2C_ADDR_W  = 5'd9,
        ST_I2C_ADDR_WW = 5'd10,
        ST_I2C_REG     = 5'd11,
        ST_I2C_REG_W   = 5'd12,
        ST_I2C_DATA_W  = 5'd13,
        ST_I2C_DATA_WW = 5'd14,
        ST_I2C_ADDR_R  = 5'd15,
        ST_I2C_ADDR_RW = 5'd16,
        ST_I2C_READ    = 5'd17,
        ST_I2C_READ_W  = 5'd18,
        // Response transmit
        ST_RESP_0      = 5'd19,
        ST_RESP_1      = 5'd20,
        ST_RESP_2      = 5'd21,
        ST_RESP_3      = 5'd22
    } state_t;

    state_t     state;
    logic [7:0] cmd_reg;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [7:0] arg0;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [7:0] arg1, arg2;
    logic [7:0] resp_status;
    logic [7:0] resp_data;
    logic       nack_seen;

    assign busy = (state != ST_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            cmd_reg       <= 8'd0;
            arg0          <= 8'd0;
            arg1          <= 8'd0;
            arg2          <= 8'd0;
            resp_status   <= STAT_OK;
            resp_data     <= 8'd0;
            nack_seen     <= 1'b0;
            uart_rx_pop   <= 1'b0;
            uart_tx_push  <= 1'b0;
            uart_tx_data  <= 8'd0;
            spi_cmd_valid <= 1'b0;
            spi_cs_hold   <= 1'b0;
            spi_tx_data   <= 8'd0;
            i2c_cmd_valid <= 1'b0;
            i2c_start     <= 1'b0;
            i2c_stop      <= 1'b0;
            i2c_read      <= 1'b0;
            i2c_ack_out   <= 1'b0;
            i2c_cmd_data  <= 8'd0;
        end else begin
            // Default single-cycle strobes low
            uart_rx_pop   <= 1'b0;
            uart_tx_push  <= 1'b0;
            spi_cmd_valid <= 1'b0;
            i2c_cmd_valid <= 1'b0;

            if (i2c_err_nack) begin
                nack_seen <= 1'b1;
            end

            if (!enable) begin
                state <= ST_IDLE;
            end else begin
                case (state)
                    ST_IDLE: begin
                        nack_seen   <= 1'b0;
                        resp_status <= STAT_OK;
                        resp_data   <= 8'd0;
                        if (!uart_rx_empty && !uart_rx_pop) begin
                            uart_rx_pop <= 1'b1;
                            if (uart_rx_data == SOF_CMD) begin
                                state <= ST_GET_CMD;
                            end
                        end
                    end

                    ST_GET_CMD: begin
                        if (!uart_rx_empty && !uart_rx_pop) begin
                            uart_rx_pop <= 1'b1;
                            cmd_reg     <= uart_rx_data;
                            case (uart_rx_data)
                                CMD_SPI_WR, CMD_SPI_RD, CMD_I2C_WR, CMD_I2C_RD, CMD_PING:
                                    state <= ST_GET_ARG0;
                                default: begin
                                    resp_status <= STAT_BAD_CMD;
                                    resp_data   <= 8'hFF;
                                    state       <= ST_RESP_0;
                                end
                            endcase
                        end
                    end

                    ST_GET_ARG0: begin
                        if (!uart_rx_empty && !uart_rx_pop) begin
                            uart_rx_pop <= 1'b1;
                            arg0        <= uart_rx_data;
                            case (cmd_reg)
                                CMD_PING: begin
                                    resp_status <= STAT_OK;
                                    resp_data   <= uart_rx_data;
                                    state       <= ST_RESP_0;
                                end
                                CMD_SPI_RD: state <= ST_SPI_B0;
                                default:    state <= ST_GET_ARG1;
                            endcase
                        end
                    end

                    ST_GET_ARG1: begin
                        if (!uart_rx_empty && !uart_rx_pop) begin
                            uart_rx_pop <= 1'b1;
                            arg1        <= uart_rx_data;
                            case (cmd_reg)
                                CMD_SPI_WR: state <= ST_SPI_B0;
                                CMD_I2C_RD: state <= ST_I2C_ADDR_W;
                                CMD_I2C_WR: state <= ST_GET_ARG2;
                                default:    state <= ST_IDLE;
                            endcase
                        end
                    end

                    ST_GET_ARG2: begin
                        if (!uart_rx_empty && !uart_rx_pop) begin
                            uart_rx_pop <= 1'b1;
                            arg2        <= uart_rx_data;
                            state       <= ST_I2C_ADDR_W;
                        end
                    end

                    // --- SPI 2-byte transaction ---
                    ST_SPI_B0: begin
                        if (spi_cmd_ready) begin
                            spi_cmd_valid <= 1'b1;
                            spi_cs_hold   <= 1'b1;
                            // MSB=1 for write, MSB=0 for read
                            spi_tx_data   <= {(cmd_reg == CMD_SPI_WR), arg0[6:0]};
                            state         <= ST_SPI_B0_WAIT;
                        end
                    end

                    ST_SPI_B0_WAIT: begin
                        if (spi_rx_valid) begin
                            state <= ST_SPI_B1;
                        end
                    end

                    ST_SPI_B1: begin
                        if (spi_cmd_ready) begin
                            spi_cmd_valid <= 1'b1;
                            spi_cs_hold   <= 1'b0;
                            spi_tx_data   <= (cmd_reg == CMD_SPI_WR) ? arg1 : 8'h00;
                            state         <= ST_SPI_B1_WAIT;
                        end
                    end

                    ST_SPI_B1_WAIT: begin
                        if (spi_rx_valid) begin
                            resp_status <= STAT_OK;
                            resp_data   <= (cmd_reg == CMD_SPI_WR) ? arg1 : spi_rx_data;
                            state       <= ST_RESP_0;
                        end
                    end

                    // --- I2C transaction ---
                    ST_I2C_ADDR_W: begin
                        if (i2c_cmd_ready) begin
                            i2c_cmd_valid <= 1'b1;
                            i2c_start     <= 1'b1;
                            i2c_stop      <= 1'b0;
                            i2c_read      <= 1'b0;
                            i2c_ack_out   <= 1'b0;
                            i2c_cmd_data  <= {arg0[6:0], 1'b0}; // Write address
                            state         <= ST_I2C_ADDR_WW;
                        end
                    end

                    ST_I2C_ADDR_WW: begin
                        if (!i2c_cmd_valid && i2c_cmd_ready) begin
                            state <= ST_I2C_REG;
                        end
                    end

                    ST_I2C_REG: begin
                        if (i2c_cmd_ready) begin
                            i2c_cmd_valid <= 1'b1;
                            i2c_start     <= 1'b0;
                            i2c_stop      <= 1'b0;
                            i2c_read      <= 1'b0;
                            i2c_ack_out   <= 1'b0;
                            i2c_cmd_data  <= arg1; // Register address
                            state         <= ST_I2C_REG_W;
                        end
                    end

                    ST_I2C_REG_W: begin
                        if (!i2c_cmd_valid && i2c_cmd_ready) begin
                            if (cmd_reg == CMD_I2C_WR) begin
                                state <= ST_I2C_DATA_W;
                            end else begin
                                state <= ST_I2C_ADDR_R;
                            end
                        end
                    end

                    ST_I2C_DATA_W: begin
                        if (i2c_cmd_ready) begin
                            i2c_cmd_valid <= 1'b1;
                            i2c_start     <= 1'b0;
                            i2c_stop      <= 1'b1;
                            i2c_read      <= 1'b0;
                            i2c_ack_out   <= 1'b0;
                            i2c_cmd_data  <= arg2; // Write data
                            state         <= ST_I2C_DATA_WW;
                        end
                    end

                    ST_I2C_DATA_WW: begin
                        if (!i2c_cmd_valid && !i2c_busy) begin
                            resp_status <= nack_seen ? STAT_NACK : STAT_OK;
                            resp_data   <= arg2;
                            state       <= ST_RESP_0;
                        end
                    end

                    ST_I2C_ADDR_R: begin
                        if (i2c_cmd_ready) begin
                            i2c_cmd_valid <= 1'b1;
                            i2c_start     <= 1'b1; // Repeated START
                            i2c_stop      <= 1'b0;
                            i2c_read      <= 1'b0;
                            i2c_ack_out   <= 1'b0;
                            i2c_cmd_data  <= {arg0[6:0], 1'b1}; // Read address
                            state         <= ST_I2C_ADDR_RW;
                        end
                    end

                    ST_I2C_ADDR_RW: begin
                        if (!i2c_cmd_valid && i2c_cmd_ready) begin
                            state <= ST_I2C_READ;
                        end
                    end

                    ST_I2C_READ: begin
                        if (i2c_cmd_ready) begin
                            i2c_cmd_valid <= 1'b1;
                            i2c_start     <= 1'b0;
                            i2c_stop      <= 1'b1;
                            i2c_read      <= 1'b1;
                            i2c_ack_out   <= 1'b1; // NACK final byte before STOP
                            i2c_cmd_data  <= 8'h00;
                            state         <= ST_I2C_READ_W;
                        end
                    end

                    ST_I2C_READ_W: begin
                        if (i2c_rx_valid) begin
                            resp_data <= i2c_rx_data;
                        end
                        if (!i2c_cmd_valid && !i2c_busy) begin
                            resp_status <= nack_seen ? STAT_NACK : STAT_OK;
                            state       <= ST_RESP_0;
                        end
                    end

                    // --- Send 4-byte response over UART TX FIFO ---
                    ST_RESP_0: begin
                        if (!uart_tx_full) begin
                            uart_tx_push <= 1'b1;
                            uart_tx_data <= SOF_RESP;
                            state        <= ST_RESP_1;
                        end
                    end

                    ST_RESP_1: begin
                        if (!uart_tx_full) begin
                            uart_tx_push <= 1'b1;
                            uart_tx_data <= cmd_reg;
                            state        <= ST_RESP_2;
                        end
                    end

                    ST_RESP_2: begin
                        if (!uart_tx_full) begin
                            uart_tx_push <= 1'b1;
                            uart_tx_data <= resp_status;
                            state        <= ST_RESP_3;
                        end
                    end

                    ST_RESP_3: begin
                        if (!uart_tx_full) begin
                            uart_tx_push <= 1'b1;
                            uart_tx_data <= resp_data;
                            state        <= ST_IDLE;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
