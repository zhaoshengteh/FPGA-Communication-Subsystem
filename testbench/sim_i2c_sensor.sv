// =============================================================================
// Module: sim_i2c_sensor
// Description: Behavioral I2C slave sensor model with 7-bit address, 256-byte
//              register map, Repeated-START read support, and optional clock
//              stretching.
// =============================================================================
`timescale 1ns / 1ps

module sim_i2c_sensor #(
    parameter logic [6:0] SLAVE_ADDR = 7'h48
) (
    input  logic clk,
    input  logic rst_n,
    input  logic stretch_en,
    input  logic scl_i,
    output logic scl_oe,
    input  logic sda_i,
    output logic sda_oe
);
    logic [7:0] regs [0:255];

    typedef enum logic [3:0] {
        S_IDLE      = 4'd0,
        S_ADDR      = 4'd1,
        S_ADDR_ACK  = 4'd2,
        S_REG_ADDR  = 4'd3,
        S_REG_ACK   = 4'd4,
        S_WR_DATA   = 4'd5,
        S_WR_ACK    = 4'd6,
        S_RD_DATA   = 4'd7,
        S_RD_ACK    = 4'd8
    } state_t;

    state_t     state;
    logic       scl_d, sda_d;
    logic [7:0] rx_byte;
    logic [7:0] tx_byte;
    logic [7:0] reg_ptr;
    logic [2:0] bit_cnt;
    logic       rw_mode;
    logic [3:0] stretch_cnt;

    wire scl_rise = !scl_d &&  scl_i;
    wire scl_fall =  scl_d && !scl_i;
    wire start_cond = scl_i && scl_d &&  sda_d && !sda_i;
    wire stop_cond  = scl_i && scl_d && !sda_d &&  sda_i;

    initial begin
        for (int i = 0; i < 256; i++) regs[i] = 8'h00;
        regs[8'h00] = 8'h5A; // WHO_AM_I
        regs[8'h01] = 8'h19; // Simulated temperature MSB (25 C)
        regs[8'h02] = 8'h40; // Simulated temperature LSB
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            scl_d       <= 1'b1;
            sda_d       <= 1'b1;
            scl_oe      <= 1'b0;
            sda_oe      <= 1'b0;
            rx_byte     <= 8'd0;
            tx_byte     <= 8'd0;
            reg_ptr     <= 8'd0;
            bit_cnt     <= 3'd7;
            rw_mode     <= 1'b0;
            stretch_cnt <= 4'd0;
        end else begin
            scl_d <= scl_i;
            sda_d <= sda_i;

            // Optional short clock stretching right after address ACK
            if (stretch_cnt > 4'd0) begin
                stretch_cnt <= stretch_cnt - 4'd1;
                scl_oe      <= (stretch_cnt > 4'd1);
            end else begin
                scl_oe <= 1'b0;
            end

            if (start_cond) begin
                state   <= S_ADDR;
                bit_cnt <= 3'd7;
                sda_oe  <= 1'b0;
            end else if (stop_cond) begin
                state  <= S_IDLE;
                sda_oe <= 1'b0;
            end else begin
                case (state)
                    S_ADDR: begin
                        if (scl_rise) begin
                            rx_byte[bit_cnt] <= sda_i;
                            if (bit_cnt == 3'd0) begin
                                if ({rx_byte[7:1]} == SLAVE_ADDR) begin
                                    rw_mode <= sda_i;
                                    state   <= S_ADDR_ACK;
                                end else begin
                                    state <= S_IDLE; // Not addressed -> NACK
                                end
                            end else begin
                                bit_cnt <= bit_cnt - 3'd1;
                            end
                        end
                    end

                    S_ADDR_ACK: begin
                        if (scl_fall) begin
                            sda_oe <= 1'b1; // Drive ACK low
                            if (stretch_en) stretch_cnt <= 4'd6;
                        end else if (scl_rise) begin
                            // Master samples ACK while SCL high
                        end
                        // Transition after ACK SCL falls
                        if (scl_fall && sda_oe) begin
                            bit_cnt <= 3'd7;
                            if (rw_mode) begin
                                tx_byte <= regs[reg_ptr];
                                sda_oe  <= ~regs[reg_ptr][7];
                                state   <= S_RD_DATA;
                            end else begin
                                sda_oe <= 1'b0;
                                state  <= S_REG_ADDR;
                            end
                        end
                    end

                    S_REG_ADDR: begin
                        if (scl_rise) begin
                            rx_byte[bit_cnt] <= sda_i;
                            if (bit_cnt == 3'd0) begin
                                reg_ptr <= {rx_byte[7:1], sda_i};
                                state   <= S_REG_ACK;
                            end else begin
                                bit_cnt <= bit_cnt - 3'd1;
                            end
                        end
                    end

                    S_REG_ACK: begin
                        if (scl_fall && !sda_oe) begin
                            sda_oe <= 1'b1;
                        end else if (scl_fall && sda_oe) begin
                            sda_oe  <= 1'b0;
                            bit_cnt <= 3'd7;
                            state   <= S_WR_DATA;
                        end
                    end

                    S_WR_DATA: begin
                        if (scl_rise) begin
                            rx_byte[bit_cnt] <= sda_i;
                            if (bit_cnt == 3'd0) begin
                                regs[reg_ptr] <= {rx_byte[7:1], sda_i};
                                reg_ptr       <= reg_ptr + 8'd1;
                                state         <= S_WR_ACK;
                            end else begin
                                bit_cnt <= bit_cnt - 3'd1;
                            end
                        end
                    end

                    S_WR_ACK: begin
                        if (scl_fall && !sda_oe) begin
                            sda_oe <= 1'b1;
                        end else if (scl_fall && sda_oe) begin
                            sda_oe  <= 1'b0;
                            bit_cnt <= 3'd7;
                            state   <= S_WR_DATA;
                        end
                    end

                    S_RD_DATA: begin
                        if (scl_fall) begin
                            if (bit_cnt == 3'd0) begin
                                sda_oe <= 1'b0; // Release SDA for Master ACK/NACK
                                state  <= S_RD_ACK;
                            end else begin
                                bit_cnt <= bit_cnt - 3'd1;
                                sda_oe  <= ~tx_byte[bit_cnt - 3'd1];
                            end
                        end
                    end

                    S_RD_ACK: begin
                        if (scl_rise) begin
                            if (sda_i == 1'b0) begin
                                // Master ACK -> prepare next register
                                reg_ptr <= reg_ptr + 8'd1;
                                tx_byte <= regs[reg_ptr + 8'd1];
                            end else begin
                                state <= S_IDLE;
                            end
                        end else if (scl_fall) begin
                            bit_cnt <= 3'd7;
                            sda_oe  <= ~tx_byte[7];
                            state   <= S_RD_DATA;
                        end
                    end

                    default: begin
                        sda_oe <= 1'b0;
                    end
                endcase
            end
        end
    end

endmodule
