// =============================================================================
// Testbench: tb_spi_i2c
// Description: Self-checking unit verification for sync_fifo, spi_master
//              (all 4 CPOL/CPHA modes + CS hold + random data), and i2c_master
//              (write, Repeated-START read, clock stretching, NACK detection).
// =============================================================================
`timescale 1ns / 1ps

module tb_spi_i2c;
    logic clk = 1'b0;
    logic rst_n;
    always #10 clk = ~clk; // 50 MHz

    int pass_cnt = 0;
    int fail_cnt = 0;

    // --- 1. FIFO DUT ---
    logic       f_clr_err, f_wr_en, f_rd_en;
    logic [7:0] f_wr_data, f_rd_data;
    logic       f_full, f_afull, f_empty, f_aempty, f_ovf, f_udf;
    logic [4:0] f_cnt;

    sync_fifo #(.DATA_WIDTH(8), .DEPTH(16)) u_fifo (
        .clk(clk), .rst_n(rst_n), .clr_err(f_clr_err),
        .wr_en(f_wr_en), .wr_data(f_wr_data), .full(f_full), .almost_full(f_afull),
        .rd_en(f_rd_en), .rd_data(f_rd_data), .empty(f_empty), .almost_empty(f_aempty),
        .count(f_cnt), .overflow_err(f_ovf), .underflow_err(f_udf)
    );

    // --- 2. SPI Master + Simulated Sensor ---
    logic [15:0] spi_div;
    logic        spi_cpol, spi_cpha, spi_cs_sel;
    logic        spi_cmd_valid, spi_cs_hold, spi_cmd_ready, spi_rx_valid, spi_busy;
    logic [7:0]  spi_tx_data, spi_rx_data;
    logic        spi_sclk, spi_mosi, spi_miso;
    logic [1:0]  spi_cs_n;

    spi_master #(.NUM_CS(2)) u_spi (
        .clk(clk), .rst_n(rst_n),
        .cfg_clk_div(spi_div), .cfg_cpol(spi_cpol), .cfg_cpha(spi_cpha), .cfg_cs_sel(spi_cs_sel),
        .cmd_valid(spi_cmd_valid), .cmd_cs_hold(spi_cs_hold), .tx_data(spi_tx_data), .cmd_ready(spi_cmd_ready),
        .rx_valid(spi_rx_valid), .rx_data(spi_rx_data), .busy(spi_busy),
        .spi_sclk(spi_sclk), .spi_mosi(spi_mosi), .spi_miso(spi_miso), .spi_cs_n(spi_cs_n)
    );

    sim_spi_sensor u_spi_sensor (
        .cpol(spi_cpol), .cpha(spi_cpha),
        .sclk(spi_sclk), .mosi(spi_mosi), .miso(spi_miso), .cs_n(spi_cs_n[0])
    );

    // --- 3. I2C Master + Simulated Sensor (open-drain wired-AND) ---
    logic [15:0] i2c_div;
    logic        i2c_cmd_valid, i2c_start, i2c_stop, i2c_read, i2c_ack_out, i2c_cmd_ready;
    logic [7:0]  i2c_cmd_data, i2c_rx_data;
    logic        i2c_rx_valid, i2c_err_nack, i2c_busy;
    logic        m_scl_oe, m_sda_oe, s_scl_oe, s_sda_oe;
    logic        stretch_en;

    wire i2c_scl_bus = !(m_scl_oe || s_scl_oe);
    wire i2c_sda_bus = !(m_sda_oe || s_sda_oe);

    i2c_master u_i2c (
        .clk(clk), .rst_n(rst_n), .cfg_clk_div(i2c_div),
        .cmd_valid(i2c_cmd_valid), .cmd_start(i2c_start), .cmd_stop(i2c_stop),
        .cmd_read(i2c_read), .cmd_ack_out(i2c_ack_out), .cmd_data(i2c_cmd_data),
        .cmd_ready(i2c_cmd_ready), .rx_valid(i2c_rx_valid), .rx_data(i2c_rx_data),
        .err_nack(i2c_err_nack), .busy(i2c_busy),
        .scl_i(i2c_scl_bus), .scl_oe(m_scl_oe), .sda_i(i2c_sda_bus), .sda_oe(m_sda_oe)
    );

    sim_i2c_sensor #(.SLAVE_ADDR(7'h48)) u_i2c_sensor (
        .clk(clk), .rst_n(rst_n), .stretch_en(stretch_en),
        .scl_i(i2c_scl_bus), .scl_oe(s_scl_oe), .sda_i(i2c_sda_bus), .sda_oe(s_sda_oe)
    );

    // Helper tasks
    task automatic spi_xfer_byte(input logic [7:0] tx_b, input logic hold, output logic [7:0] rx_b);
        begin
            @(posedge clk);
            while (!spi_cmd_ready) @(posedge clk);
            spi_tx_data   <= tx_b;
            spi_cs_hold   <= hold;
            spi_cmd_valid <= 1'b1;
            @(posedge clk);
            spi_cmd_valid <= 1'b0;
            while (!spi_rx_valid) @(posedge clk);
            rx_b = spi_rx_data;
            if (!hold) begin
                while (spi_busy) @(posedge clk);
            end
        end
    endtask

    task automatic i2c_step(
        input  logic       st,
        input  logic       sp,
        input  logic       rd,
        input  logic       ack_o,
        input  logic [7:0] data_in,
        output logic [7:0] data_out,
        output logic       nack_seen
    );
        begin
            nack_seen = 1'b0;
            data_out  = 8'h00;
            @(posedge clk);
            while (!i2c_cmd_ready) @(posedge clk);
            i2c_start     <= st;
            i2c_stop      <= sp;
            i2c_read      <= rd;
            i2c_ack_out   <= ack_o;
            i2c_cmd_data  <= data_in;
            i2c_cmd_valid <= 1'b1;
            @(posedge clk);
            i2c_cmd_valid <= 1'b0;
            @(posedge clk);
            while ((sp && i2c_busy) || (!sp && !i2c_cmd_ready)) begin
                if (i2c_err_nack) nack_seen = 1'b1;
                if (i2c_rx_valid) data_out  = i2c_rx_data;
                @(posedge clk);
            end
            if (i2c_err_nack) nack_seen = 1'b1;
            if (i2c_rx_valid) data_out  = i2c_rx_data;
        end
    endtask

    initial begin
        logic [7:0] tmp, rx_b;
        logic       nack;
        logic [7:0] expected_q [0:15];

        rst_n         = 1'b0;
        f_clr_err     = 1'b0; f_wr_en = 1'b0; f_rd_en = 1'b0; f_wr_data = 8'd0;
        spi_div       = 16'd4; spi_cpol = 1'b0; spi_cpha = 1'b0; spi_cs_sel = 1'b0;
        spi_cmd_valid = 1'b0; spi_cs_hold = 1'b0; spi_tx_data = 8'd0;
        i2c_div       = 16'd6; i2c_cmd_valid = 1'b0; i2c_start = 1'b0; i2c_stop = 1'b0;
        i2c_read      = 1'b0; i2c_ack_out = 1'b0; i2c_cmd_data = 8'd0;
        stretch_en    = 1'b0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // =====================================================================
        // PART 1: FIFO Tests (Fill, Overflow, Drain, Underflow, Clear Errors)
        // =====================================================================
        $display("[TB_SPI_I2C] Testing sync_fifo...");
        for (int i = 0; i < 16; i++) begin
            expected_q[i] = $urandom_range(0, 255);
            @(posedge clk);
            f_wr_en   <= 1'b1;
            f_wr_data <= expected_q[i];
        end
        @(posedge clk);
        // Trigger overflow on 17th write
        f_wr_en   <= 1'b1;
        f_wr_data <= 8'hEE;
        @(posedge clk);
        f_wr_en   <= 1'b0;
        @(posedge clk);

        if (f_full && f_ovf && f_cnt == 5'd16) pass_cnt++;
        else begin $display("FAIL [FIFO full/ovf]: full=%b ovf=%b cnt=%0d", f_full, f_ovf, f_cnt); fail_cnt++; end

        // Drain and check data integrity
        for (int i = 0; i < 16; i++) begin
            #1;
            if (f_rd_data === expected_q[i]) pass_cnt++;
            else begin $display("FAIL [FIFO data %0d]: exp=0x%02h got=0x%02h", i, expected_q[i], f_rd_data); fail_cnt++; end
            f_rd_en <= 1'b1;
            @(posedge clk);
        end
        // Trigger underflow on 17th read
        f_rd_en <= 1'b1;
        @(posedge clk);
        f_rd_en <= 1'b0;
        @(posedge clk);
        #1;
        if (f_empty && f_udf) pass_cnt++;
        else begin $display("FAIL [FIFO empty/udf]: empty=%b udf=%b", f_empty, f_udf); fail_cnt++; end

        f_clr_err <= 1'b1; @(posedge clk); f_clr_err <= 1'b0; @(posedge clk);
        if (!f_ovf && !f_udf) pass_cnt++;
        else begin $display("FAIL [FIFO clr_err]"); fail_cnt++; end

        // =====================================================================
        // PART 2: SPI Master Tests (All 4 CPOL/CPHA modes + Random Registers)
        // =====================================================================
        for (int mode = 0; mode < 4; mode++) begin
            spi_cpol = mode[1];
            spi_cpha = mode[0];
            repeat (4) @(posedge clk);
            $display("[TB_SPI_I2C] Testing SPI Mode %0d (CPOL=%0b, CPHA=%0b)...", mode, spi_cpol, spi_cpha);

            // Read WHO_AM_I (reg 0x00 -> expect 0xA5)
            spi_xfer_byte(8'h00, 1'b1, tmp);
            spi_xfer_byte(8'h00, 1'b0, rx_b);
            if (rx_b === 8'hA5) pass_cnt++;
            else begin $display("FAIL [SPI M%0d WHO_AM_I]: exp=0xA5 got=0x%02h", mode, rx_b); fail_cnt++; end

            // Randomized write + readback across 4 registers
            for (int r = 0; r < 4; r++) begin
                automatic logic [6:0] addr = 7'h10 + r[6:0] + (mode * 4);
                automatic logic [7:0] val  = $urandom_range(1, 254);
                spi_xfer_byte({1'b1, addr}, 1'b1, tmp);
                spi_xfer_byte(val,          1'b0, tmp);

                spi_xfer_byte({1'b0, addr}, 1'b1, tmp);
                spi_xfer_byte(8'h00,        1'b0, rx_b);
                if (rx_b === val) pass_cnt++;
                else begin $display("FAIL [SPI M%0d R/W addr=0x%02h]: exp=0x%02h got=0x%02h", mode, addr, val, rx_b); fail_cnt++; end
            end
        end

        // =====================================================================
        // PART 3: I2C Master Tests (Read, Write, Stretch, NACK Detection)
        // =====================================================================
        $display("[TB_SPI_I2C] Testing I2C Master (standard + clock stretching + NACK)...");

        // Read WHO_AM_I from slave 0x48, reg 0x00 -> expect 0x5A
        i2c_step(1'b1, 1'b0, 1'b0, 1'b0, {7'h48, 1'b0}, tmp, nack);
        if (!nack) pass_cnt++; else begin $display("FAIL [I2C addr W NACK]"); fail_cnt++; end
        i2c_step(1'b0, 1'b0, 1'b0, 1'b0, 8'h00, tmp, nack);
        if (!nack) pass_cnt++; else begin $display("FAIL [I2C reg NACK]"); fail_cnt++; end
        i2c_step(1'b1, 1'b0, 1'b0, 1'b0, {7'h48, 1'b1}, tmp, nack); // Repeated START
        if (!nack) pass_cnt++; else begin $display("FAIL [I2C addr R NACK]"); fail_cnt++; end
        i2c_step(1'b0, 1'b1, 1'b1, 1'b1, 8'h00, rx_b, nack);        // Read + NACK + STOP
        if (rx_b === 8'h5A) pass_cnt++;
        else begin $display("FAIL [I2C WHO_AM_I]: exp=0x5A got=0x%02h", rx_b); fail_cnt++; end

        // Write + Readback with clock stretching enabled
        stretch_en = 1'b1;
        for (int k = 0; k < 5; k++) begin
            automatic logic [7:0] reg_a = 8'h20 + k[7:0];
            automatic logic [7:0] wval  = $urandom_range(1, 254);

            // Write reg_a = wval
            i2c_step(1'b1, 1'b0, 1'b0, 1'b0, {7'h48, 1'b0}, tmp, nack);
            i2c_step(1'b0, 1'b0, 1'b0, 1'b0, reg_a,         tmp, nack);
            i2c_step(1'b0, 1'b1, 1'b0, 1'b0, wval,          tmp, nack);

            // Read back reg_a
            i2c_step(1'b1, 1'b0, 1'b0, 1'b0, {7'h48, 1'b0}, tmp, nack);
            i2c_step(1'b0, 1'b0, 1'b0, 1'b0, reg_a,         tmp, nack);
            i2c_step(1'b1, 1'b0, 1'b0, 1'b0, {7'h48, 1'b1}, tmp, nack);
            i2c_step(1'b0, 1'b1, 1'b1, 1'b1, 8'h00,         rx_b, nack);

            if (rx_b === wval) pass_cnt++;
            else begin $display("FAIL [I2C R/W stretch reg=0x%02h]: exp=0x%02h got=0x%02h", reg_a, wval, rx_b); fail_cnt++; end
        end

        // NACK detection on non-existent slave address 0x55
        stretch_en = 1'b0;
        i2c_step(1'b1, 1'b1, 1'b0, 1'b0, {7'h55, 1'b0}, tmp, nack);
        if (nack) pass_cnt++;
        else begin $display("FAIL [I2C NACK test]: expected NACK on invalid address 0x55"); fail_cnt++; end

        $display("=============================================");
        $display("TB_SPI_I2C RESULT: PASS=%0d, FAIL=%0d", pass_cnt, fail_cnt);
        $display("=============================================");
        if (fail_cnt != 0) $fatal(1, "TB_SPI_I2C FAILED");
        $finish;
    end
endmodule
