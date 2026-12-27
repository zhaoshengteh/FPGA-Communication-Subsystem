// =============================================================================
// Testbench: tb_uart
// Description: Self-checking unit verification for uart_tx and uart_rx covering
//              8N1, 8E1, 8O1, 7E1, 8N2, randomized payloads, framing error,
//              parity error, start-bit glitch rejection, and mid-frame reset.
// =============================================================================
`timescale 1ns / 1ps

module tb_uart;
    logic        clk = 1'b0;
    logic        rst_n;
    logic [15:0] cfg_baud_div;
    logic        cfg_data_7bit;
    logic        cfg_parity_en;
    logic        cfg_parity_odd;
    logic        cfg_two_stop;

    logic        tx_valid;
    logic [7:0]  tx_data;
    logic        tx_ready;
    logic        tx_busy;
    logic        tx_line;
    logic        rx_line;
    logic        inject_override;
    logic        inject_val;

    logic        rx_valid;
    logic [7:0]  rx_data;
    logic        err_frame;
    logic        err_parity;
    logic        rx_busy;

    int pass_cnt = 0;
    int fail_cnt = 0;

    always #10 clk = ~clk; // 50 MHz

    assign rx_line = inject_override ? inject_val : tx_line;

    uart_tx #(.DEFAULT_BAUD_DIV(16)) u_tx (
        .clk            (clk),
        .rst_n          (rst_n),
        .cfg_baud_div   (cfg_baud_div),
        .cfg_data_7bit  (cfg_data_7bit),
        .cfg_parity_en  (cfg_parity_en),
        .cfg_parity_odd (cfg_parity_odd),
        .cfg_two_stop   (cfg_two_stop),
        .tx_valid       (tx_valid),
        .tx_data        (tx_data),
        .tx_ready       (tx_ready),
        .tx_busy        (tx_busy),
        .tx             (tx_line)
    );

    uart_rx #(.DEFAULT_BAUD_DIV(16)) u_rx (
        .clk            (clk),
        .rst_n          (rst_n),
        .cfg_baud_div   (cfg_baud_div),
        .cfg_data_7bit  (cfg_data_7bit),
        .cfg_parity_en  (cfg_parity_en),
        .cfg_parity_odd (cfg_parity_odd),
        .rx             (rx_line),
        .rx_valid       (rx_valid),
        .rx_data        (rx_data),
        .err_frame      (err_frame),
        .err_parity     (err_parity),
        .rx_busy        (rx_busy)
    );

    task automatic send_and_check(input logic [7:0] byte_val);
        logic [7:0] exp_val;
        int timeout;
        begin
            exp_val = cfg_data_7bit ? {1'b0, byte_val[6:0]} : byte_val;
            @(posedge clk);
            while (!tx_ready) @(posedge clk);
            tx_data  <= byte_val;
            tx_valid <= 1'b1;
            @(posedge clk);
            tx_valid <= 1'b0;

            timeout = 0;
            while (!rx_valid && !err_frame && !err_parity && timeout < 1000) begin
                @(posedge clk);
                timeout++;
            end

            if (rx_valid && rx_data === exp_val && !err_frame && !err_parity) begin
                pass_cnt++;
            end else begin
                $display("FAIL [UART loopback]: sent=0x%02h exp=0x%02h got=0x%02h valid=%b frame_err=%b par_err=%b",
                         byte_val, exp_val, rx_data, rx_valid, err_frame, err_parity);
                fail_cnt++;
            end
            // Wait for TX stop bit to complete
            while (tx_busy) @(posedge clk);
            repeat (4) @(posedge clk);
        end
    endtask

    initial begin
        rst_n           = 1'b0;
        cfg_baud_div    = 16'd16;
        cfg_data_7bit   = 1'b0;
        cfg_parity_en   = 1'b0;
        cfg_parity_odd  = 1'b0;
        cfg_two_stop    = 1'b0;
        tx_valid        = 1'b0;
        tx_data         = 8'h00;
        inject_override = 1'b0;
        inject_val      = 1'b1;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // 1. Test 8N1 directed + 20 randomized bytes
        $display("[TB_UART] Testing 8N1 mode...");
        send_and_check(8'h00);
        send_and_check(8'hFF);
        send_and_check(8'hA5);
        send_and_check(8'h5A);
        for (int i = 0; i < 20; i++) begin
            send_and_check($urandom_range(0, 255));
        end

        // 2. Test 8E1 (even parity)
        $display("[TB_UART] Testing 8E1 mode...");
        cfg_parity_en  = 1'b1;
        cfg_parity_odd = 1'b0;
        for (int i = 0; i < 10; i++) send_and_check($urandom_range(0, 255));

        // 3. Test 8O1 (odd parity) + different baud divider
        $display("[TB_UART] Testing 8O1 mode at baud_div=12...");
        cfg_baud_div   = 16'd12;
        cfg_parity_odd = 1'b1;
        for (int i = 0; i < 10; i++) send_and_check($urandom_range(0, 255));

        // 4. Test 7E2 (7-bit data, even parity, 2 stop bits)
        $display("[TB_UART] Testing 7E2 mode...");
        cfg_baud_div   = 16'd16;
        cfg_data_7bit  = 1'b1;
        cfg_parity_en  = 1'b1;
        cfg_parity_odd = 1'b0;
        cfg_two_stop   = 1'b1;
        for (int i = 0; i < 10; i++) send_and_check($urandom_range(0, 127));

        // 5. Parity error injection test
        $display("[TB_UART] Testing parity error detection...");
        cfg_data_7bit   = 1'b0;
        cfg_parity_en   = 1'b1;
        cfg_parity_odd  = 1'b0;
        cfg_two_stop    = 1'b0;
        inject_override = 1'b1;
        inject_val      = 1'b1;
        repeat (20) @(posedge clk);
        // Send 0x55 (4 ones -> even parity bit should be 0, inject 1)
        inject_val = 1'b0; repeat (16) @(posedge clk); // Start
        for (int b = 0; b < 8; b++) begin
            inject_val = (8'h55 >> b) & 1'b1;
            repeat (16) @(posedge clk);
        end
        inject_val = 1'b1; repeat (16) @(posedge clk); // Wrong parity bit
        inject_val = 1'b1;                             // Stop bit
        begin : blk_par_err
            logic saw_par_err;
            saw_par_err = 1'b0;
            for (int c = 0; c < 32; c++) begin
                @(posedge clk);
                if (err_parity) saw_par_err = 1'b1;
            end
            if (saw_par_err) pass_cnt++;
            else begin
                $display("FAIL [UART parity error]: err_parity not asserted");
                fail_cnt++;
            end
        end

        // 6. Framing error injection test (stop bit = 0)
        $display("[TB_UART] Testing framing error detection...");
        cfg_parity_en = 1'b0;
        inject_val    = 1'b1; repeat (20) @(posedge clk);
        inject_val    = 1'b0; repeat (16) @(posedge clk); // Start
        for (int b = 0; b < 8; b++) begin
            inject_val = 1'b1;
            repeat (16) @(posedge clk);
        end
        inject_val = 1'b0; // Bad stop bit
        begin : blk_frm_err
            logic saw_frm_err;
            saw_frm_err = 1'b0;
            for (int c = 0; c < 32; c++) begin
                @(posedge clk);
                if (err_frame) saw_frm_err = 1'b1;
            end
            inject_val = 1'b1;
            repeat (20) @(posedge clk);
            if (saw_frm_err) pass_cnt++;
            else begin
                $display("FAIL [UART framing error]: err_frame not asserted");
                fail_cnt++;
            end
        end

        // 7. Start-bit glitch rejection test
        $display("[TB_UART] Testing start-bit glitch rejection...");
        inject_val = 1'b0; repeat (3) @(posedge clk); // Brief 3-cycle glitch
        inject_val = 1'b1; repeat (20) @(posedge clk);
        if (!rx_busy && !rx_valid) pass_cnt++;
        else begin
            $display("FAIL [UART glitch rejection]: rx triggered on glitch");
            fail_cnt++;
        end

        // 8. Mid-transmission reset recovery test
        $display("[TB_UART] Testing reset recovery...");
        inject_override = 1'b0;
        @(posedge clk);
        tx_data  <= 8'hC3;
        tx_valid <= 1'b1;
        @(posedge clk);
        tx_valid <= 1'b0;
        repeat (30) @(posedge clk);
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);
        if (tx_ready && !tx_busy && !rx_busy && tx_line === 1'b1) begin
            pass_cnt++;
        end else begin
            $display("FAIL [UART reset]: unclean post-reset state");
            fail_cnt++;
        end
        send_and_check(8'h3C);

        $display("=============================================");
        $display("TB_UART RESULT: PASS=%0d, FAIL=%0d", pass_cnt, fail_cnt);
        $display("=============================================");
        if (fail_cnt != 0) $fatal(1, "TB_UART FAILED");
        $finish;
    end
endmodule
