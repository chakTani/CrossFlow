`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : timer_controller
// Description : Seconds countdown timer. A one-second clock-enable (tick) is
//               generated from a counter and CLK_FREQ_HZ (no divided clock).
//
//               Priority (highest first):
//                 1. reset       -> everything cleared
//                 2. start_timer -> load duration, restart divider, active = 1
//                                   (wins over a simultaneous tick or expiry)
//                 3. one-second tick while active -> decrement seconds, or
//                                   expire when the last second elapses
//
//               timer_expired is a one-system-clock-cycle pulse.
//               Reset style: synchronous, active-high (matches the other
//               CrossFlow modules).
//
//               Timing: a start registered at clock edge 0 produces the
//               expiry pulse at edge (duration_seconds * CLK_FREQ_HZ).
//////////////////////////////////////////////////////////////////////////////////

module timer_controller #(
    parameter integer CLK_FREQ_HZ = 50000000
)(
    input  wire       clk,               // System clock
    input  wire       reset,             // Synchronous active-high reset
    input  wire       start_timer,       // Load duration and (re)start countdown
    input  wire [5:0] duration_seconds,  // Valid range 1..30

    output reg        timer_expired,     // One-clock-cycle pulse at expiry
    output reg        timer_active       // HIGH while counting down
);

    // One-second divider (32 bits covers any realistic CLK_FREQ_HZ)
    reg [31:0] divider_count;

    // Remaining whole seconds
    reg [5:0]  seconds_remaining;

    // One-second clock-enable: HIGH on the last clock cycle of each second
    wire second_tick = (divider_count == (CLK_FREQ_HZ - 1));

    always @(posedge clk) begin
        if (reset) begin
            divider_count     <= 32'd0;
            seconds_remaining <= 6'd0;
            timer_active      <= 1'b0;
            timer_expired     <= 1'b0;
        end
        else begin
            // Default: expired is a single-cycle pulse
            timer_expired <= 1'b0;

            if (start_timer) begin
                // New start: highest priority after reset. Discards any
                // running countdown and restarts the one-second divider.
                seconds_remaining <= duration_seconds;
                divider_count     <= 32'd0;
                timer_active      <= 1'b1;
            end
            else if (timer_active) begin
                if (second_tick) begin
                    divider_count <= 32'd0;
                    if (seconds_remaining <= 6'd1) begin
                        // Last second elapsed: stop and pulse expired
                        seconds_remaining <= 6'd0;
                        timer_active      <= 1'b0;
                        timer_expired     <= 1'b1;
                    end
                    else begin
                        seconds_remaining <= seconds_remaining - 6'd1;
                    end
                end
                else begin
                    divider_count <= divider_count + 32'd1;
                end
            end
            // Inactive and no start: hold (nothing counts after expiry)
        end
    end

endmodule