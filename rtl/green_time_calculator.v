`timescale 1ns / 1ps
//==============================================================================
// Module  : green_time_calculator
// Project : CrossFlow - FPGA adaptive traffic intersection management
// Target  : Verilog-2001, Xilinx Vivado 2018.2
//
// Purpose : Converts a phase demand score P (0-6) into a green duration
//           G = 10 + (3 x P) seconds.
//
//           P : 0  1  2  3  4  5  6
//           G : 10 13 16 19 22 25 28
//
// Notes   : * The formula and timings are provisional design parameters; they
//             are set by the localparams below.
//           * phase_demand > 6 is clamped to 6.
//           * green_duration is registered and holds its value while
//             calculate is LOW.
//           * duration_valid is high for one clock per clock in which
//             calculate was sampled high (one pulse per calculate pulse).
//           * No timer or clock divider here - timer_controller handles timing.
//==============================================================================
module green_time_calculator (
    input  wire       clk,
    input  wire       reset,           // synchronous, active-high
    input  wire [2:0] phase_demand,    // selected phase demand score, 0-6
    input  wire       calculate,       // one-cycle pulse: start a calculation

    output reg  [5:0] green_duration,  // seconds (max 28)
    output reg        duration_valid   // one-clock pulse when updated
);

    //--------------------------------------------------------------------------
    // Provisional design parameters
    //--------------------------------------------------------------------------
    localparam [5:0] BASE_GREEN  = 6'd10;  // seconds at zero demand
    localparam [2:0] MAX_DEMAND  = 3'd6;   // highest valid demand score

    //--------------------------------------------------------------------------
    // Combinational: clamp, then G = BASE + 3P  (3P = 2P + P)
    // Maximum result = 10 + 18 = 28, fits in 6 bits.
    //--------------------------------------------------------------------------
    wire [2:0] demand_clamped = (phase_demand > MAX_DEMAND) ? MAX_DEMAND
                                                            : phase_demand;

    wire [5:0] duration_next  = BASE_GREEN
                              + {2'b00, demand_clamped, 1'b0}   // 2P
                              + {3'b000, demand_clamped};       // P

    //--------------------------------------------------------------------------
    // Registered output
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        if (reset) begin
            green_duration <= 6'd0;
            duration_valid <= 1'b0;
        end else begin
            duration_valid <= 1'b0;             // default: pulse is one clock
            if (calculate) begin
                green_duration <= duration_next;
                duration_valid <= 1'b1;
            end
        end
    end

endmodule