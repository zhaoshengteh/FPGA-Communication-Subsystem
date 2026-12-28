// =============================================================================
// Module: sim_spi_sensor
// Description: Behavioral SPI slave sensor model supporting all 4 SPI modes
//              (CPOL/CPHA). Protocol: Byte 0 = {WR_N_RD, ADDR[6:0]},
//              Byte 1 = WRITE_DATA (if MSB=1) or READ_DATA returned on MISO.
// =============================================================================
`timescale 1ns / 1ps

module sim_spi_sensor (
    input  logic cpol,
    input  logic cpha,
    input  logic sclk,
    input  logic mosi,
    output logic miso,
    input  logic cs_n
);
    logic [7:0] regs [0:127];
    logic [7:0] rx_shift;
    logic [7:0] tx_shift;
    int         bit_cnt;
    int         byte_cnt;
    logic       is_write;
    logic [6:0] reg_addr;
    logic [7:0] completed_byte;

    // Effective sampling/shifting clocks based on CPOL/CPHA
    wire sample_clk = (cpol ^ cpha) ? ~sclk : sclk; // Rising edge = sample
    wire shift_clk  = ~sample_clk;                   // Rising edge = shift

    initial begin
        for (int i = 0; i < 128; i++) regs[i] = 8'h00;
        regs[7'h00] = 8'hA5; // WHO_AM_I ID
        regs[7'h01] = 8'h24; // Simulated temperature reading (36 C)
        regs[7'h02] = 8'h81; // Status register
        miso        = 1'b0;
        bit_cnt     = 0;
        byte_cnt    = 0;
        rx_shift    = 8'h00;
        tx_shift    = 8'h00;
        is_write    = 1'b0;
        reg_addr    = 7'h00;
    end

    // Reset framing when CS deasserted
    always @(posedge cs_n or negedge cs_n) begin
        if (cs_n) begin
            bit_cnt  <= 0;
            byte_cnt <= 0;
            miso     <= 1'b0;
        end else begin
            bit_cnt  <= 0;
            byte_cnt <= 0;
            tx_shift <= 8'hFF;
            if (!cpha) miso <= 1'b1;
        end
    end

    // Sample MOSI on active sample edge
    always @(posedge sample_clk) begin
        if (!cs_n) begin
            rx_shift <= {rx_shift[6:0], mosi};
            if (bit_cnt == 7) begin
                completed_byte = {rx_shift[6:0], mosi};
                bit_cnt <= 0;
                if (byte_cnt == 0) begin
                    is_write <= completed_byte[7];
                    reg_addr <= completed_byte[6:0];
                    if (!completed_byte[7]) begin
                        tx_shift <= regs[completed_byte[6:0]];
                    end else begin
                        tx_shift <= 8'h00;
                    end
                    byte_cnt <= 1;
                end else begin
                    if (is_write) begin
                        regs[reg_addr] <= completed_byte;
                    end
                    byte_cnt <= byte_cnt + 1;
                end
            end else begin
                bit_cnt <= bit_cnt + 1;
            end
        end
    end

    // Drive MISO on shift edge
    always @(posedge shift_clk) begin
        if (!cs_n) begin
            miso     <= tx_shift[7];
            tx_shift <= {tx_shift[6:0], 1'b0};
        end
    end

endmodule
