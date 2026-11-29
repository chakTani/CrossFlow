`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : uart_receiver
// Description : 8N1 UART receiver (8 data bits, no parity, 1 stop bit,
//               LSB first, idle HIGH).
//
//   - rx is passed through a two-register synchroniser.
//   - A third register holds the previous synchronised value so the
//     falling edge (start of the start bit) can be detected.
//   - One clock counter times everything; no divided clock is generated.
//   - The start bit is checked at its centre, every data bit is sampled at
//     its centre, and the stop bit is checked at its centre.
//   - data_out is only updated, and data_valid only pulsed (one clock cycle),
//     when the stop bit is HIGH. A bad stop bit discards the frame.
//
//   Reset: synchronous, active-high (same as the other CrossFlow modules).
//   Requirement: CLKS_PER_BIT >= 4.
//////////////////////////////////////////////////////////////////////////////////

module uart_receiver #(
    parameter integer CLK_FREQ_HZ  = 50000000,
    parameter integer BAUD_RATE    = 9600,
    parameter integer CLKS_PER_BIT = CLK_FREQ_HZ / BAUD_RATE
)(
    input  wire       clk,         // System clock
    input  wire       reset,       // Synchronous active-high reset
    input  wire       rx,          // Serial input, idle HIGH (asynchronous)

    output reg  [7:0] data_out,    // Last valid received byte
    output reg        data_valid   // One-clock-cycle pulse on a valid byte
);

    // ------------------------------------------------------------------
    // Counter sizing (Verilog-2001 constant function, no $clog2)
    // ------------------------------------------------------------------
    function integer clog2;
        input integer value;
        integer v;
        begin
            v = value - 1;
            for (clog2 = 0; v > 0; clog2 = clog2 + 1)
                v = v >> 1;
        end
    endfunction

    localparam integer CNT_W    = clog2(CLKS_PER_BIT);
    localparam integer HALF_BIT = CLKS_PER_BIT / 2;

    // ------------------------------------------------------------------
    // FSM state encoding
    // ------------------------------------------------------------------
    localparam [1:0] S_IDLE  = 2'd0;   // waiting for a falling edge
    localparam [1:0] S_START = 2'd1;   // wait to the middle of the start bit
    localparam [1:0] S_DATA  = 2'd2;   // sample 8 data bits
    localparam [1:0] S_STOP  = 2'd3;   // sample the stop bit

    reg [1:0]       state;
    reg [CNT_W-1:0] clk_cnt;       // clock counter for bit timing
    reg [2:0]       bit_idx;       // data bit index 0..7
    reg [7:0]       rx_shift;      // shift register for incoming bits

    // Two-register synchroniser plus previous value for edge detection
    reg rx_sync1;
    reg rx_sync2;
    reg rx_prev;

    wire falling_edge = rx_prev & ~rx_sync2;

    always @(posedge clk) begin
        if (reset) begin
            rx_sync1   <= 1'b1;      // idle level
            rx_sync2   <= 1'b1;
            rx_prev    <= 1'b1;
            state      <= S_IDLE;
            clk_cnt    <= {CNT_W{1'b0}};
            bit_idx    <= 3'd0;
            rx_shift   <= 8'd0;
            data_out   <= 8'd0;
            data_valid <= 1'b0;
        end
        else begin
            // Synchroniser chain runs in every state
            rx_sync1 <= rx;
            rx_sync2 <= rx_sync1;
            rx_prev  <= rx_sync2;

            // Default: data_valid is a single-cycle pulse
            data_valid <= 1'b0;

            case (state)
                // ---------------------------------------------------
                S_IDLE: begin
                    if (falling_edge) begin
                        clk_cnt <= {CNT_W{1'b0}};
                        state   <= S_START;
                    end
                end

                // ---------------------------------------------------
                // Wait half a bit, then verify the start bit is still LOW.
                // A HIGH here was a glitch: return to idle.
                S_START: begin
                    if (clk_cnt == HALF_BIT - 1) begin
                        clk_cnt <= {CNT_W{1'b0}};
                        if (rx_sync2 == 1'b0) begin
                            bit_idx <= 3'd0;
                            state   <= S_DATA;
                        end
                        else begin
                            state <= S_IDLE;
                        end
                    end
                    else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                // ---------------------------------------------------
                // One full bit period after the previous sample point
                // is the centre of the next bit. LSB arrives first, so each
                // new bit enters at the MSB and the register shifts right.
                S_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt  <= {CNT_W{1'b0}};
                        rx_shift <= {rx_sync2, rx_shift[7:1]};
                        if (bit_idx == 3'd7)
                            state <= S_STOP;
                        else
                            bit_idx <= bit_idx + 1'b1;
                    end
                    else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                // ---------------------------------------------------
                // Sample the stop bit at its centre. HIGH = valid frame.
                // LOW = framing error: discard. Either way return to idle
                // (half a stop bit early, so back-to-back frames work).
                S_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= {CNT_W{1'b0}};
                        state   <= S_IDLE;
                        if (rx_sync2 == 1'b1) begin
                            data_out   <= rx_shift;
                            data_valid <= 1'b1;
                        end
                    end
                    else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule