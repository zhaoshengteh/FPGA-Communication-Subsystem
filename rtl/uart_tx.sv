// =============================================================================
// Module: uart_tx
// Description: Synthesizable UART transmitter with runtime-configurable baud
//              rate divisor, 7/8-bit data width, optional even/odd parity,
//              and 1/2 stop bits.
// =============================================================================
`timescale 1ns / 1ps

module uart_tx #(
    parameter int DEFAULT_BAUD_DIV = 434 // 50 MHz / 115200 baud
) (
    input  logic        clk,
    input  logic        rst_n,

    // Runtime configuration
    input  logic [15:0] cfg_baud_div,   // Clocks per bit (>= 2)
    input  logic        cfg_data_7bit,  // 0: 8 data bits, 1: 7 data bits
    input  logic        cfg_parity_en,  // 1: enable parity bit
    input  logic        cfg_parity_odd, // 0: even parity, 1: odd parity
    input  logic        cfg_two_stop,   // 0: 1 stop bit, 1: 2 stop bits

    // Transmit handshake
    input  logic        tx_valid,
    input  logic [7:0]  tx_data,
    output logic        tx_ready,
    output logic        tx_busy,

    // Serial output
    output logic        tx
);
    typedef enum logic [2:0] {
        ST_IDLE   = 3'd0,
        ST_START  = 3'd1,
        ST_DATA   = 3'd2,
        ST_PARITY = 3'd3,
        ST_STOP   = 3'd4
    } state_t;

    state_t      state;
    logic [15:0] baud_cnt;
    logic [15:0] baud_lim;
    logic [2:0]  bit_idx;
    logic [2:0]  last_bit;
    logic [7:0]  shift_reg;
    logic        parity_bit;
    logic        stop_idx;

    wire [15:0] eff_baud = (cfg_baud_div < 16'd2) ? DEFAULT_BAUD_DIV[15:0] : cfg_baud_div;

    assign tx_ready = (state == ST_IDLE);
    assign tx_busy  = (state != ST_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            baud_cnt   <= 16'd0;
            baud_lim   <= DEFAULT_BAUD_DIV[15:0] - 16'd1;
            bit_idx    <= 3'd0;
            last_bit   <= 3'd7;
            shift_reg  <= 8'd0;
            parity_bit <= 1'b0;
            stop_idx   <= 1'b0;
            tx         <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    tx <= 1'b1;
                    if (tx_valid) begin
                        shift_reg  <= tx_data;
                        baud_lim   <= eff_baud - 16'd1;
                        baud_cnt   <= 16'd0;
                        bit_idx    <= 3'd0;
                        last_bit   <= cfg_data_7bit ? 3'd6 : 3'd7;
                        parity_bit <= cfg_data_7bit
                                      ? ((^tx_data[6:0]) ^ cfg_parity_odd)
                                      : ((^tx_data[7:0]) ^ cfg_parity_odd);
                        stop_idx   <= 1'b0;
                        tx         <= 1'b0; // Start bit
                        state      <= ST_START;
                    end
                end

                ST_START: begin
                    tx <= 1'b0;
                    if (baud_cnt == baud_lim) begin
                        baud_cnt <= 16'd0;
                        tx       <= shift_reg[0];
                        state    <= ST_DATA;
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                ST_DATA: begin
                    tx <= shift_reg[0];
                    if (baud_cnt == baud_lim) begin
                        baud_cnt  <= 16'd0;
                        shift_reg <= {1'b0, shift_reg[7:1]};
                        if (bit_idx == last_bit) begin
                            if (cfg_parity_en) begin
                                tx    <= parity_bit;
                                state <= ST_PARITY;
                            end else begin
                                tx    <= 1'b1;
                                state <= ST_STOP;
                            end
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                            tx      <= shift_reg[1];
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                ST_PARITY: begin
                    tx <= parity_bit;
                    if (baud_cnt == baud_lim) begin
                        baud_cnt <= 16'd0;
                        tx       <= 1'b1;
                        state    <= ST_STOP;
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                ST_STOP: begin
                    tx <= 1'b1;
                    if (baud_cnt == baud_lim) begin
                        baud_cnt <= 16'd0;
                        if (cfg_two_stop && !stop_idx) begin
                            stop_idx <= 1'b1;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                    tx    <= 1'b1;
                end
            endcase
        end
    end

endmodule
