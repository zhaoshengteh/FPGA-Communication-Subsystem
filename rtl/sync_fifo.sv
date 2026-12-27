// =============================================================================
// Module: sync_fifo
// Description: Parameterized First-Word-Fall-Through (FWFT) Synchronous FIFO
//              with programmable almost-full/almost-empty flags and sticky
//              overflow/underflow error detection.
// =============================================================================
`timescale 1ns / 1ps

module sync_fifo #(
    parameter int DATA_WIDTH         = 8,
    parameter int DEPTH              = 16, // Must be a power of 2 (>= 2)
    parameter int ALMOST_FULL_THRESH = DEPTH - 2,
    parameter int ALMOST_EMPTY_THRESH= 2
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    clr_err,

    // Write interface
    input  logic                    wr_en,
    input  logic [DATA_WIDTH-1:0]   wr_data,
    output logic                    full,
    output logic                    almost_full,

    // Read interface (FWFT: rd_data reflects head whenever !empty)
    input  logic                    rd_en,
    output logic [DATA_WIDTH-1:0]   rd_data,
    output logic                    empty,
    output logic                    almost_empty,

    // Status & error flags
    output logic [$clog2(DEPTH):0]  count,
    output logic                    overflow_err,
    output logic                    underflow_err
);
    localparam int ADDR_W = $clog2(DEPTH);

    logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];
    logic [ADDR_W:0]       wr_ptr;
    logic [ADDR_W:0]       rd_ptr;

    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    assign count        = wr_ptr - rd_ptr;
    assign empty        = (wr_ptr == rd_ptr);
    assign full         = (wr_ptr[ADDR_W] != rd_ptr[ADDR_W]) &&
                          (wr_ptr[ADDR_W-1:0] == rd_ptr[ADDR_W-1:0]);
    assign almost_full  = (count >= ALMOST_FULL_THRESH[ADDR_W:0]);
    assign almost_empty = (count <= ALMOST_EMPTY_THRESH[ADDR_W:0]);
    assign rd_data      = mem[rd_ptr[ADDR_W-1:0]];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr        <= '0;
            rd_ptr        <= '0;
            overflow_err  <= 1'b0;
            underflow_err <= 1'b0;
        end else begin
            if (do_wr) begin
                mem[wr_ptr[ADDR_W-1:0]] <= wr_data;
                wr_ptr                  <= wr_ptr + 1'b1;
            end
            if (do_rd) begin
                rd_ptr <= rd_ptr + 1'b1;
            end

            if (clr_err) begin
                overflow_err  <= 1'b0;
                underflow_err <= 1'b0;
            end else begin
                if (wr_en && full)  overflow_err  <= 1'b1;
                if (rd_en && empty) underflow_err <= 1'b1;
            end
        end
    end

endmodule
