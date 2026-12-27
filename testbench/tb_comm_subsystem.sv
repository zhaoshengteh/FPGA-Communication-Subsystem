// =============================================================================
// Testbench: tb_comm_subsystem
// Description: Full end-to-end system-level testbench for comm_subsystem_top.
//              Demonstrates receiving host UART commands, executing live SPI
//              and I2C sensor transactions via the hardware command bridge,
//              returning structured UART responses, handling errors, and
//              verifying register-file control.
// =============================================================================
`timescale 1ns / 1ps

module tb_comm_subsystem;
    localparam int BAUD_DIV = 16;

    logic        clk = 1'b0;
    logic        rst_n;
    always #10 clk = ~clk; // 50 MHz

    // Register bus
    logic        reg_wr_en, reg_rd_en;
    logic [7:0]  reg_addr;
    logic [31:0] reg_wdata, reg_rdata;

    // UART lines (host <-> FPGA)
    logic        host_tx_line;
    logic        fpga_tx_line;

    // Host-side UART BFM using our verified UART TX/RX
    logic        host_tx_valid, host_tx_ready, host_tx_busy;
    logic [7:0]  host_tx_data;
    logic        host_rx_valid, host_rx_busy, host_err_f, host_err_p;
    logic [7:0]  host_rx_data;

    // SPI lines
    logic        spi_sclk, spi_mosi, spi_miso;
    logic [1:0]  spi_cs_n;

    // I2C open-drain lines
    logic        m_scl_oe, m_sda_oe, s_scl_oe, s_sda_oe;
    wire         i2c_scl = !(m_scl_oe || s_scl_oe);
    wire         i2c_sda = !(m_sda_oe || s_sda_oe);

    int pass_cnt = 0;
    int fail_cnt = 0;

    // DUT
    comm_subsystem_top #(
        .FIFO_DEPTH        (16),
        .DEFAULT_UART_BAUD (BAUD_DIV),
        .DEFAULT_SPI_DIV   (4),
        .DEFAULT_I2C_DIV   (6)
    ) u_dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .reg_wr_en   (reg_wr_en),
        .reg_rd_en   (reg_rd_en),
        .reg_addr    (reg_addr),
        .reg_wdata   (reg_wdata),
        .reg_rdata   (reg_rdata),
        .uart_rx_pin (host_tx_line),
        .uart_tx_pin (fpga_tx_line),
        .spi_sclk    (spi_sclk),
        .spi_mosi    (spi_mosi),
        .spi_miso    (spi_miso),
        .spi_cs_n    (spi_cs_n),
        .i2c_scl_i   (i2c_scl),
        .i2c_scl_oe  (m_scl_oe),
        .i2c_sda_i   (i2c_sda),
        .i2c_sda_oe  (m_sda_oe)
    );

    // External simulated SPI sensor on CS0 (Mode 0)
    sim_spi_sensor u_spi_sensor (
        .cpol (1'b0),
        .cpha (1'b0),
        .sclk (spi_sclk),
        .mosi (spi_mosi),
        .miso (spi_miso),
        .cs_n (spi_cs_n[0])
    );

    // External simulated I2C sensor at 7-bit address 0x48
    sim_i2c_sensor #(.SLAVE_ADDR(7'h48)) u_i2c_sensor (
        .clk        (clk),
        .rst_n      (rst_n),
        .stretch_en (1'b0),
        .scl_i      (i2c_scl),
        .scl_oe     (s_scl_oe),
        .sda_i      (i2c_sda),
        .sda_oe     (s_sda_oe)
    );

    // Host UART TX/RX BFM
    uart_tx #(.DEFAULT_BAUD_DIV(BAUD_DIV)) u_host_tx (
        .clk(clk), .rst_n(rst_n),
        .cfg_baud_div(BAUD_DIV[15:0]), .cfg_data_7bit(1'b0),
        .cfg_parity_en(1'b0), .cfg_parity_odd(1'b0), .cfg_two_stop(1'b0),
        .tx_valid(host_tx_valid), .tx_data(host_tx_data),
        .tx_ready(host_tx_ready), .tx_busy(host_tx_busy), .tx(host_tx_line)
    );

    uart_rx #(.DEFAULT_BAUD_DIV(BAUD_DIV)) u_host_rx (
        .clk(clk), .rst_n(rst_n),
        .cfg_baud_div(BAUD_DIV[15:0]), .cfg_data_7bit(1'b0),
        .cfg_parity_en(1'b0), .cfg_parity_odd(1'b0),
        .rx(fpga_tx_line), .rx_valid(host_rx_valid), .rx_data(host_rx_data),
        .err_frame(host_err_f), .err_parity(host_err_p), .rx_busy(host_rx_busy)
    );

    // Register access tasks
    task automatic reg_write(input logic [7:0] addr, input logic [31:0] data);
        begin
            @(posedge clk);
            reg_addr  <= addr;
            reg_wdata <= data;
            reg_wr_en <= 1'b1;
            @(posedge clk);
            reg_wr_en <= 1'b0;
        end
    endtask

    task automatic reg_read(input logic [7:0] addr, output logic [31:0] data);
        begin
            @(posedge clk);
            reg_addr  <= addr;
            reg_rd_en <= 1'b1;
            @(posedge clk);
            reg_rd_en <= 1'b0;
            @(posedge clk);
            data = reg_rdata;
        end
    endtask

    // Host UART send/receive tasks
    task automatic host_send_byte(input logic [7:0] b);
        begin
            @(posedge clk);
            while (!host_tx_ready) @(posedge clk);
            host_tx_data  <= b;
            host_tx_valid <= 1'b1;
            @(posedge clk);
            host_tx_valid <= 1'b0;
            while (host_tx_busy) @(posedge clk);
        end
    endtask

    task automatic host_recv_resp(
        output logic [7:0] sof,
        output logic [7:0] cmd,
        output logic [7:0] stat,
        output logic [7:0] data
    );
        logic [7:0] buf4 [0:3];
        int timeout;
        begin
            for (int i = 0; i < 4; i++) begin
                timeout = 0;
                while (!host_rx_valid && timeout < 10000) begin
                    @(posedge clk);
                    timeout++;
                end
                if (!host_rx_valid) begin
                    $display("FAIL [Host UART timeout waiting for response byte %0d]", i);
                    fail_cnt++;
                    buf4[i] = 8'hFF;
                end else begin
                    buf4[i] = host_rx_data;
                    @(posedge clk);
                end
            end
            sof  = buf4[0];
            cmd  = buf4[1];
            stat = buf4[2];
            data = buf4[3];
        end
    endtask

    task automatic check_resp(
        input string       label,
        input logic [7:0]  exp_cmd,
        input logic [7:0]  exp_stat,
        input logic [7:0]  exp_data
    );
        logic [7:0] r_sof, r_cmd, r_stat, r_data;
        begin
            host_recv_resp(r_sof, r_cmd, r_stat, r_data);
            if (r_sof === 8'h55 && r_cmd === exp_cmd && r_stat === exp_stat && r_data === exp_data) begin
                $display("  PASS [%s]: SOF=0x%02h CMD=0x%02h STAT=0x%02h DATA=0x%02h",
                         label, r_sof, r_cmd, r_stat, r_data);
                pass_cnt++;
            end else begin
                $display("  FAIL [%s]: got [0x%02h, 0x%02h, 0x%02h, 0x%02h], exp [0x55, 0x%02h, 0x%02h, 0x%02h]",
                         label, r_sof, r_cmd, r_stat, r_data, exp_cmd, exp_stat, exp_data);
                fail_cnt++;
            end
        end
    endtask

    initial begin
        logic [31:0] rval;

        $dumpfile("results/comm_subsystem.vcd");
        $dumpvars(0, tb_comm_subsystem);

        rst_n         = 1'b0;
        reg_wr_en     = 1'b0;
        reg_rd_en     = 1'b0;
        reg_addr      = 8'h00;
        reg_wdata     = 32'd0;
        host_tx_valid = 1'b0;
        host_tx_data  = 8'd0;

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);

        // ---------------------------------------------------------------------
        // 1. Register-File Configuration Check
        // ---------------------------------------------------------------------
        $display("[TB_SUBSYS] 1. Verifying register-file configuration...");
        reg_read(8'h08, rval);
        if (rval[15:0] == BAUD_DIV[15:0]) pass_cnt++;
        else begin $display("FAIL [REG UART_CFG]: got 0x%08h", rval); fail_cnt++; end

        // Enable Hardware UART-to-SPI/I2C Command Bridge
        reg_write(8'h00, 32'h0000_0001);
        reg_read(8'h00, rval);
        if (rval[0] === 1'b1) pass_cnt++;
        else begin $display("FAIL [REG CTRL enable]"); fail_cnt++; end

        // ---------------------------------------------------------------------
        // 2. UART -> PING Command
        // ---------------------------------------------------------------------
        $display("[TB_SUBSYS] 2. Testing UART PING command...");
        host_send_byte(8'hAA);
        host_send_byte(8'h05);
        host_send_byte(8'h42);
        check_resp("UART_PING", 8'h05, 8'h00, 8'h42);

        // ---------------------------------------------------------------------
        // 3. UART -> SPI Sensor Read WHO_AM_I (reg 0x00 = 0xA5) & TEMP (0x01 = 0x24)
        // ---------------------------------------------------------------------
        $display("[TB_SUBSYS] 3. Testing UART -> SPI sensor read/write...");
        host_send_byte(8'hAA); host_send_byte(8'h02); host_send_byte(8'h00);
        check_resp("SPI_RD_WHOAMI", 8'h02, 8'h00, 8'hA5);

        host_send_byte(8'hAA); host_send_byte(8'h02); host_send_byte(8'h01);
        check_resp("SPI_RD_TEMP", 8'h02, 8'h00, 8'h24);

        // Write SPI sensor reg 0x15 = 0x7E, then read it back
        host_send_byte(8'hAA); host_send_byte(8'h01); host_send_byte(8'h15); host_send_byte(8'h7E);
        check_resp("SPI_WR_REG15", 8'h01, 8'h00, 8'h7E);

        host_send_byte(8'hAA); host_send_byte(8'h02); host_send_byte(8'h15);
        check_resp("SPI_RD_REG15", 8'h02, 8'h00, 8'h7E);

        // ---------------------------------------------------------------------
        // 4. UART -> I2C Sensor Read WHO_AM_I (dev 0x48, reg 0x00 = 0x5A)
        // ---------------------------------------------------------------------
        $display("[TB_SUBSYS] 4. Testing UART -> I2C sensor read/write...");
        host_send_byte(8'hAA); host_send_byte(8'h04); host_send_byte(8'h48); host_send_byte(8'h00);
        check_resp("I2C_RD_WHOAMI", 8'h04, 8'h00, 8'h5A);

        // Write I2C sensor dev 0x48, reg 0x05 = 0xC3, then read it back
        host_send_byte(8'hAA); host_send_byte(8'h03); host_send_byte(8'h48); host_send_byte(8'h05); host_send_byte(8'hC3);
        check_resp("I2C_WR_REG05", 8'h03, 8'h00, 8'hC3);

        host_send_byte(8'hAA); host_send_byte(8'h04); host_send_byte(8'h48); host_send_byte(8'h05);
        check_resp("I2C_RD_REG05", 8'h04, 8'h00, 8'hC3);

        // ---------------------------------------------------------------------
        // 5. Error Handling: I2C NACK (invalid slave 0x50) + Unknown Command
        // ---------------------------------------------------------------------
        $display("[TB_SUBSYS] 5. Testing error handling (I2C NACK & unknown CMD)...");
        host_send_byte(8'hAA); host_send_byte(8'h03); host_send_byte(8'h50); host_send_byte(8'h01); host_send_byte(8'h99);
        check_resp("I2C_NACK_ERR", 8'h03, 8'h01, 8'h99);

        // Verify sticky I2C NACK status bit in STATUS register (bit 10)
        reg_read(8'h04, rval);
        if (rval[10] === 1'b1) pass_cnt++;
        else begin $display("FAIL [STATUS I2C NACK bit]: status=0x%08h", rval); fail_cnt++; end

        // Clear sticky error and re-check
        reg_write(8'h00, 32'h0000_0003); // Keep bridge_en=1, pulse clr_errors=1
        reg_read(8'h04, rval);
        if (rval[10] === 1'b0) pass_cnt++;
        else begin $display("FAIL [STATUS clear I2C NACK]: status=0x%08h", rval); fail_cnt++; end

        // Unknown command 0xEE -> expect STAT_BAD_CMD (0x02)
        host_send_byte(8'hAA); host_send_byte(8'hEE);
        check_resp("UNKNOWN_CMD", 8'hEE, 8'h02, 8'hFF);

        $display("=============================================");
        $display("TB_COMM_SUBSYSTEM RESULT: PASS=%0d, FAIL=%0d", pass_cnt, fail_cnt);
        $display("=============================================");
        if (fail_cnt != 0) $fatal(1, "TB_COMM_SUBSYSTEM FAILED");
        $finish;
    end
endmodule
