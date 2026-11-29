`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : phase_priority_selector
// Description : Combinational selection of the next traffic phase to serve,
//               based on the phase demand scores and the last served phase.
//
//               Phase encoding (selected_phase and last_served_phase):
//                 1'b0 = North-South
//                 1'b1 = East-West
//
//               Decision rules:
//                 1. ns_demand >  ew_demand                  -> North-South (0)
//                 2. ew_demand >  ns_demand                  -> East-West   (1)
//                 3. ns_demand == ew_demand, last_served = 0 -> East-West   (1)
//                 4. ns_demand == ew_demand, last_served = 1 -> North-South (0)
//
//               Valid demand range is 0 to 6 for both inputs.
//               No emergency or pedestrian handling is included here; those
//               belong to separate modules.
//////////////////////////////////////////////////////////////////////////////////

module phase_priority_selector (
    input  wire [2:0] ns_demand,          // North-South demand (0..6)
    input  wire [2:0] ew_demand,          // East-West demand   (0..6)
    input  wire       last_served_phase,  // 0 = NS, 1 = EW

    output reg        selected_phase      // 0 = NS, 1 = EW
);

    // Purely combinational decision logic.
    // selected_phase is assigned on every path, so no latch is inferred.
    always @(*) begin
        if (ns_demand > ew_demand) begin
            // Rule 1: NS has higher demand
            selected_phase = 1'b0;
        end
        else if (ew_demand > ns_demand) begin
            // Rule 2: EW has higher demand
            selected_phase = 1'b1;
        end
        else begin
            // Rules 3 and 4: demands are equal, so alternate.
            // last_served = 0 (NS) -> select EW (1)
            // last_served = 1 (EW) -> select NS (0)
            selected_phase = ~last_served_phase;
        end
    end

endmodule