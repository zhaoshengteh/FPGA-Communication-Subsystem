// =============================================================================
// Module: i2c_master
// Description: Synthesizable I2C Master supporting START, Repeated-START, STOP,
//              8-bit read/write transfers, ACK/NACK generation and detection,
//              configurable clock rate, and slave clock stretching.
//              Uses open-drain outputs: *_oe = 1 drives line LOW, 0 releases.
// =============================================================================
`timescale 1ns / 1ps

module i2c_master (
    input  logic        clk,
    input  logic        rst_n,

    // Configuration: quarter-SCL period in system clock cycles (>= 2)
    input  logic [15:0] cfg_clk_div,

    // Byte-level command interface
    input  logic        cmd_valid,
    input  logic        cmd_start,   // Issue START / Repeated-START before byte
    input  logic        cmd_stop,    // Issue STOP after byte
    input  logic        cmd_read,    // 1: read byte from slave, 0: write byte
    input  logic        cmd_ack_out, // On read: 0=send ACK, 1=send NACK
    input  logic [7:0]  cmd_data,    // Byte to transmit on write
    output logic        cmd_ready,

    // Read data and status
    output logic        rx_valid,
    output logic [7:0]  rx_data,
    output logic        err_nack,    // 1-cycle pulse if slave NACKs write byte
    output logic        busy,

    // Open-drain I2C lines (1 = drive low, 0 = high-Z pulled up externally)
    input  logic        scl_i,
    output logic        scl_oe,
    input  logic        sda_i,
    output logic        sda_oe
);
    typedef enum logic [3:0] {
        ST_IDLE       = 4'd0,
        ST_START_0    = 4'd1,
        ST_START_1    = 4'd2,
        ST_START_2    = 4'd3,
        ST_BIT_0      = 4'd4,
        ST_BIT_1      = 4'd5,
        ST_BIT_2      = 4'd6,
        ST_BIT_3      = 4'd7,
        ST_ACK_0      = 4'd8,
        ST_ACK_1      = 4'd9,
        ST_ACK_2      = 4'd10,
        ST_ACK_3      = 4'd11,
        ST_STOP_0     = 4'd12,
        ST_STOP_1     = 4'd13,
        ST_STOP_2     = 4'd14,
        ST_WAIT_NEXT  = 4'd15
    } state_t;

    // 2-FF synchronizers for external SCL/SDA inputs
    logic scl_meta, scl_sync;
    logic sda_meta, sda_sync;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_meta <= 1'b1; scl_sync <= 1'b1;
            sda_meta <= 1'b1; sda_sync <= 1'b1;
        end else begin
            scl_meta <= scl_i; scl_sync <= scl_meta;
            sda_meta <= sda_i; sda_sync <= sda_meta;
        end
    end

    state_t      state;
    logic [15:0] div_cnt;
    logic [15:0] div_lim;
    logic [2:0]  bit_cnt;
    logic [7:0]  tx_shift;
    logic [7:0]  rx_shift;
    logic        lat_stop;
    logic        lat_read;
    logic        lat_ack_out;
    logic        bus_active;

    wire [15:0] eff_div = (cfg_clk_div < 16'd2) ? 16'd2 : cfg_clk_div;
    wire        tick    = (div_cnt == div_lim);

    assign cmd_ready = (state == ST_IDLE) || (state == ST_WAIT_NEXT);
    assign busy      = (state != ST_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            div_cnt     <= 16'd0;
            div_lim     <= 16'd1;
            bit_cnt     <= 3'd0;
            tx_shift    <= 8'd0;
            rx_shift    <= 8'd0;
            lat_stop    <= 1'b0;
            lat_read    <= 1'b0;
            lat_ack_out <= 1'b0;
            bus_active  <= 1'b0;
            rx_valid    <= 1'b0;
            rx_data     <= 8'd0;
            err_nack    <= 1'b0;
            scl_oe      <= 1'b0;
            sda_oe      <= 1'b0;
        end else begin
            rx_valid <= 1'b0;
            err_nack <= 1'b0;

            case (state)
                ST_IDLE, ST_WAIT_NEXT: begin
                    div_cnt <= 16'd0;
                    if (state == ST_IDLE) begin
                        scl_oe     <= 1'b0;
                        sda_oe     <= 1'b0;
                        bus_active <= 1'b0;
                    end
                    if (cmd_valid) begin
                        div_lim     <= eff_div - 16'd1;
                        lat_stop    <= cmd_stop;
                        lat_read    <= cmd_read;
                        lat_ack_out <= cmd_ack_out;
                        tx_shift    <= cmd_data;
                        rx_shift    <= 8'd0;
                        bit_cnt     <= 3'd7;
                        if (cmd_start || !bus_active) begin
                            // Prepare SDA high before releasing SCL for START / Sr
                            sda_oe     <= 1'b0;
                            scl_oe     <= bus_active ? 1'b1 : 1'b0;
                            bus_active <= 1'b1;
                            state      <= ST_START_0;
                        end else begin
                            scl_oe <= 1'b1;
                            sda_oe <= cmd_read ? 1'b0 : ~cmd_data[7];
                            state  <= ST_BIT_0;
                        end
                    end
                end

                // START / Repeated-START sequence
                ST_START_0: begin
                    // Release SCL high while SDA is high
                    sda_oe <= 1'b0;
                    scl_oe <= 1'b0;
                    if (scl_sync) begin // Support clock stretching
                        if (tick) begin
                            div_cnt <= 16'd0;
                            sda_oe  <= 1'b1; // Pull SDA low while SCL high (START)
                            state   <= ST_START_1;
                        end else begin
                            div_cnt <= div_cnt + 16'd1;
                        end
                    end
                end

                ST_START_1: begin
                    sda_oe <= 1'b1;
                    scl_oe <= 1'b0;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        scl_oe  <= 1'b1; // Pull SCL low to start clocking data
                        state   <= ST_START_2;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_START_2: begin
                    scl_oe <= 1'b1;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        sda_oe  <= lat_read ? 1'b0 : ~tx_shift[7];
                        state   <= ST_BIT_0;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                // 8 Data Bits (4 quarter-bit phases per bit)
                ST_BIT_0: begin
                    scl_oe <= 1'b1;
                    sda_oe <= lat_read ? 1'b0 : ~tx_shift[7];
                    if (tick) begin
                        div_cnt <= 16'd0;
                        scl_oe  <= 1'b0; // Release SCL high
                        state   <= ST_BIT_1;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_BIT_1: begin
                    scl_oe <= 1'b0;
                    if (scl_sync) begin // Clock stretching check
                        if (tick) begin
                            div_cnt <= 16'd0;
                            if (lat_read) begin
                                rx_shift <= {rx_shift[6:0], sda_sync};
                            end
                            state <= ST_BIT_2;
                        end else begin
                            div_cnt <= div_cnt + 16'd1;
                        end
                    end
                end

                ST_BIT_2: begin
                    scl_oe <= 1'b0;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        scl_oe  <= 1'b1; // Pull SCL low
                        state   <= ST_BIT_3;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_BIT_3: begin
                    scl_oe <= 1'b1;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        if (bit_cnt == 3'd0) begin
                            // Move to ACK/NACK bit
                            sda_oe <= lat_read ? ~lat_ack_out : 1'b0;
                            state  <= ST_ACK_0;
                        end else begin
                            bit_cnt  <= bit_cnt - 3'd1;
                            tx_shift <= {tx_shift[6:0], 1'b0};
                            sda_oe   <= lat_read ? 1'b0 : ~tx_shift[6];
                            state    <= ST_BIT_0;
                        end
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                // 9th bit: ACK/NACK
                ST_ACK_0: begin
                    scl_oe <= 1'b1;
                    sda_oe <= lat_read ? ~lat_ack_out : 1'b0;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        scl_oe  <= 1'b0; // Release SCL high
                        state   <= ST_ACK_1;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_ACK_1: begin
                    scl_oe <= 1'b0;
                    if (scl_sync) begin
                        if (tick) begin
                            div_cnt <= 16'd0;
                            if (!lat_read && sda_sync) begin
                                // Slave did not pull SDA low -> NACK
                                err_nack <= 1'b1;
                            end
                            if (lat_read) begin
                                rx_valid <= 1'b1;
                                rx_data  <= rx_shift;
                            end
                            state <= ST_ACK_2;
                        end else begin
                            div_cnt <= div_cnt + 16'd1;
                        end
                    end
                end

                ST_ACK_2: begin
                    scl_oe <= 1'b0;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        scl_oe  <= 1'b1; // Pull SCL low
                        state   <= ST_ACK_3;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_ACK_3: begin
                    scl_oe <= 1'b1;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        if (lat_stop) begin
                            sda_oe <= 1'b1; // Ensure SDA is low before STOP
                            state  <= ST_STOP_0;
                        end else begin
                            sda_oe <= 1'b0;
                            state  <= ST_WAIT_NEXT;
                        end
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                // STOP condition: SCL high, then SDA low->high
                ST_STOP_0: begin
                    scl_oe <= 1'b1;
                    sda_oe <= 1'b1;
                    if (tick) begin
                        div_cnt <= 16'd0;
                        scl_oe  <= 1'b0; // Release SCL high
                        state   <= ST_STOP_1;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                ST_STOP_1: begin
                    scl_oe <= 1'b0;
                    sda_oe <= 1'b1;
                    if (scl_sync) begin
                        if (tick) begin
                            div_cnt <= 16'd0;
                            sda_oe  <= 1'b0; // Release SDA high while SCL high (STOP)
                            state   <= ST_STOP_2;
                        end else begin
                            div_cnt <= div_cnt + 16'd1;
                        end
                    end
                end

                ST_STOP_2: begin
                    scl_oe <= 1'b0;
                    sda_oe <= 1'b0;
                    if (tick) begin
                        div_cnt    <= 16'd0;
                        bus_active <= 1'b0;
                        state      <= ST_IDLE;
                    end else begin
                        div_cnt <= div_cnt + 16'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
