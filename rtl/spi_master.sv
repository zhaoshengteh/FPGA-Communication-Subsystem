// =============================================================================
// Module: spi_master
// Description: Full-duplex SPI Master supporting all 4 CPOL/CPHA modes (0..3),
//              configurable SCLK divider, multi-CS selection, and multi-byte
//              CS hold for burst sensor transactions.
// =============================================================================
`timescale 1ns / 1ps

module spi_master #(
    parameter int NUM_CS = 2
) (
    input  logic                      clk,
    input  logic                      rst_n,

    // Configuration
    input  logic [15:0]               cfg_clk_div, // Half-SCLK cycles (>= 1)
    input  logic                      cfg_cpol,    // Clock polarity
    input  logic                      cfg_cpha,    // Clock phase
    input  logic [$clog2(NUM_CS)-1:0] cfg_cs_sel,  // Target chip select index

    // Byte transaction interface
    input  logic                      cmd_valid,
    input  logic                      cmd_cs_hold, // Keep CS low after byte
    input  logic [7:0]                tx_data,
    output logic                      cmd_ready,

    output logic                      rx_valid,
    output logic [7:0]                rx_data,
    output logic                      busy,

    // SPI physical pins
    output logic                      spi_sclk,
    output logic                      spi_mosi,
    input  logic                      spi_miso,
    output logic [NUM_CS-1:0]         spi_cs_n
);
    typedef enum logic [2:0] {
        ST_IDLE    = 3'd0,
        ST_SETUP   = 3'd1,
        ST_LEADING = 3'd2,
        ST_TRAIL   = 3'd3,
        ST_HOLD    = 3'd4,
        ST_DONE    = 3'd5
    } state_t;

    state_t      state;
    logic [15:0] div_cnt;
    logic [15:0] div_lim;
    logic [2:0]  bit_cnt;
    logic [7:0]  tx_shift;
    logic [7:0]  rx_shift;
    logic        lat_cpol;
    logic        lat_cpha;
    logic        lat_cs_hold;
    logic [$clog2(NUM_CS)-1:0] lat_cs_sel;

    wire [15:0] eff_div = (cfg_clk_div == 16'd0) ? 16'd1 : cfg_clk_div;

    assign cmd_ready = (state == ST_IDLE) || (state == ST_HOLD);
    assign busy      = (state != ST_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            div_cnt     <= 16'd0;
            div_lim     <= 16'd0;
            bit_cnt     <= 3'd0;
            tx_shift    <= 8'd0;
            rx_shift    <= 8'd0;
            lat_cpol    <= 1'b0;
            lat_cpha    <= 1'b0;
            lat_cs_hold <= 1'b0;
            lat_cs_sel  <= '0;
            rx_valid    <= 1'b0;
            rx_data     <= 8'd0;
            spi_sclk    <= 1'b0;
            spi_mosi    <= 1'b0;
            spi_cs_n    <= {NUM_CS{1'b1}};
        end else begin
            rx_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    spi_sclk <= cfg_cpol;
                    spi_cs_n <= {NUM_CS{1'b1}};
                    if (cmd_valid) begin
                        lat_cpol    <= cfg_cpol;
                        lat_cpha    <= cfg_cpha;
                        lat_cs_hold <= cmd_cs_hold;
                        lat_cs_sel  <= cfg_cs_sel;
                        div_lim     <= eff_div - 16'd1;
                        div_cnt     <= 16'd0;
                        bit_cnt     <= 3'd7;
                        tx_shift    <= tx_data;
                        rx_shift    <= 8'd0;
                        spi_sclk    <= cfg_cpol;
                        spi_cs_n    <= ~({{(NUM_CS-1){1'b0}}, 1'b1} << cfg_cs_sel);
                        if (!cfg_cpha) begin
                            spi_mosi <= tx_data[7];
                        end
                        state <= ST_SETUP;
                    end
                end

                ST_SETUP: begin
                    // Half-cycle CS setup time before first SCLK edge
                    if (div_cnt == div_lim) begin
                        div_cnt  <= 16'd0;
                        spi_sclk <= ~lat_cpol; // Leading edge
                        if (lat_cpha) begin
                            // CPHA=1: drive MOSI on leading edge
                            spi_mosi <= tx_shift[7];
                        end else begin
                            // CPHA=0: sample MISO on leading edge
                            rx_shift <= {rx_shift[6:0], spi_miso};
                        end
                        state <= ST_LEADING;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_LEADING: begin
                    // Wait half period, then generate trailing edge
                    if (div_cnt == div_lim) begin
                        div_cnt  <= 16'd0;
                        spi_sclk <= lat_cpol; // Trailing edge
                        if (lat_cpha) begin
                            // CPHA=1: sample MISO on trailing edge
                            rx_shift <= {rx_shift[6:0], spi_miso};
                            tx_shift <= {tx_shift[6:0], 1'b0};
                        end else begin
                            // CPHA=0: shift MOSI on trailing edge for next bit
                            tx_shift <= {tx_shift[6:0], 1'b0};
                            if (bit_cnt != 3'd0) begin
                                spi_mosi <= tx_shift[6];
                            end
                        end
                        state <= ST_TRAIL;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_TRAIL: begin
                    if (div_cnt == div_lim) begin
                        div_cnt <= 16'd0;
                        if (bit_cnt == 3'd0) begin
                            rx_valid <= 1'b1;
                            rx_data  <= rx_shift;
                            if (lat_cs_hold) begin
                                state <= ST_HOLD;
                            end else begin
                                state <= ST_DONE;
                            end
                        end else begin
                            bit_cnt  <= bit_cnt - 3'd1;
                            spi_sclk <= ~lat_cpol; // Next leading edge
                            if (lat_cpha) begin
                                spi_mosi <= tx_shift[7];
                            end else begin
                                rx_shift <= {rx_shift[6:0], spi_miso};
                            end
                            state <= ST_LEADING;
                        end
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_HOLD: begin
                    // Keep CS asserted between bytes in a burst transfer
                    spi_sclk <= lat_cpol;
                    if (cmd_valid) begin
                        lat_cs_hold <= cmd_cs_hold;
                        div_lim     <= eff_div - 16'd1;
                        div_cnt     <= 16'd0;
                        bit_cnt     <= 3'd7;
                        tx_shift    <= tx_data;
                        rx_shift    <= 8'd0;
                        if (!lat_cpha) begin
                            spi_mosi <= tx_data[7];
                        end
                        state <= ST_SETUP;
                    end
                end

                ST_DONE: begin
                    // Deassert CS cleanly after trailing hold
                    spi_cs_n <= {NUM_CS{1'b1}};
                    spi_sclk <= lat_cpol;
                    state    <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
