// =============================================================================
// Module: uart_rx
// Description: Synthesizable UART receiver with 2-FF input synchronizer,
//              center-bit sampling, configurable baud rate, 7/8-bit data width,
//              even/odd parity checking, and framing/parity error reporting.
// =============================================================================
`timescale 1ns / 1ps

module uart_rx #(
    parameter int DEFAULT_BAUD_DIV = 434
) (
    input  logic        clk,
    input  logic        rst_n,

    // Runtime configuration
    input  logic [15:0] cfg_baud_div,   // Clocks per bit (>= 4)
    input  logic        cfg_data_7bit,  // 0: 8 data bits, 1: 7 data bits
    input  logic        cfg_parity_en,  // 1: check parity bit
    input  logic        cfg_parity_odd, // 0: even parity, 1: odd parity

    // Serial input
    input  logic        rx,

    // Received byte output
    output logic        rx_valid,
    output logic [7:0]  rx_data,
    output logic        err_frame,      // 1-cycle pulse on stop-bit framing error
    output logic        err_parity,     // 1-cycle pulse on parity mismatch
    output logic        rx_busy
);
    typedef enum logic [2:0] {
        ST_IDLE   = 3'd0,
        ST_START  = 3'd1,
        ST_DATA   = 3'd2,
        ST_PARITY = 3'd3,
        ST_STOP   = 3'd4
    } state_t;

    // 2-FF synchronizer + edge detector
    logic rx_meta, rx_sync, rx_prev;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_meta <= 1'b1;
            rx_sync <= 1'b1;
            rx_prev <= 1'b1;
        end else begin
            rx_meta <= rx;
            rx_sync <= rx_meta;
            rx_prev <= rx_sync;
        end
    end

    wire rx_fall = rx_prev && !rx_sync;
    wire [15:0] eff_baud = (cfg_baud_div < 16'd4) ? DEFAULT_BAUD_DIV[15:0] : cfg_baud_div;

    state_t      state;
    logic [15:0] baud_cnt;
    logic [15:0] baud_full;
    logic [15:0] baud_half;
    logic [2:0]  bit_idx;
    logic [2:0]  last_bit;
    logic [7:0]  shift_reg;
    logic        parity_ok;

    assign rx_busy = (state != ST_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            baud_cnt   <= 16'd0;
            baud_full  <= DEFAULT_BAUD_DIV[15:0] - 16'd1;
            baud_half  <= (DEFAULT_BAUD_DIV[15:0] >> 1) - 16'd1;
            bit_idx    <= 3'd0;
            last_bit   <= 3'd7;
            shift_reg  <= 8'd0;
            parity_ok  <= 1'b1;
            rx_valid   <= 1'b0;
            rx_data    <= 8'd0;
            err_frame  <= 1'b0;
            err_parity <= 1'b0;
        end else begin
            rx_valid   <= 1'b0;
            err_frame  <= 1'b0;
            err_parity <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (rx_fall) begin
                        baud_full <= eff_baud - 16'd1;
                        baud_half <= (eff_baud >> 1) - 16'd1;
                        baud_cnt  <= 16'd0;
                        bit_idx   <= 3'd0;
                        last_bit  <= cfg_data_7bit ? 3'd6 : 3'd7;
                        shift_reg <= 8'd0;
                        parity_ok <= 1'b1;
                        state     <= ST_START;
                    end
                end

                ST_START: begin
                    // Verify start bit is still low at midpoint
                    if (baud_cnt == baud_half) begin
                        baud_cnt <= 16'd0;
                        if (rx_sync == 1'b0) begin
                            state <= ST_DATA;
                        end else begin
                            // Glitch rejection
                            state <= ST_IDLE;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                ST_DATA: begin
                    if (baud_cnt == baud_full) begin
                        baud_cnt <= 16'd0;
                        shift_reg[bit_idx] <= rx_sync;
                        if (bit_idx == last_bit) begin
                            if (cfg_parity_en) begin
                                state <= ST_PARITY;
                            end else begin
                                state <= ST_STOP;
                            end
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                ST_PARITY: begin
                    if (baud_cnt == baud_full) begin
                        baud_cnt <= 16'd0;
                        // Compare received parity against expected
                        if (cfg_data_7bit) begin
                            parity_ok <= (rx_sync == ((^shift_reg[6:0]) ^ cfg_parity_odd));
                        end else begin
                            parity_ok <= (rx_sync == ((^shift_reg[7:0]) ^ cfg_parity_odd));
                        end
                        state <= ST_STOP;
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                ST_STOP: begin
                    if (baud_cnt == baud_full) begin
                        baud_cnt <= 16'd0;
                        state    <= ST_IDLE;
                        if (rx_sync == 1'b0) begin
                            err_frame <= 1'b1;
                        end else if (cfg_parity_en && !parity_ok) begin
                            err_parity <= 1'b1;
                        end else begin
                            rx_valid <= 1'b1;
                            rx_data  <= cfg_data_7bit ? {1'b0, shift_reg[6:0]} : shift_reg;
                        end
                    end else begin
                        baud_cnt <= baud_cnt + 16'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
