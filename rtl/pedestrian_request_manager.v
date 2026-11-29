`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : pedestrian_request_manager
// Description : Latches a one-cycle pedestrian request pulse and holds
//               pedestrian_pending HIGH until the traffic controller confirms
//               service with a one-cycle request_served pulse.
//
//               Priority (highest first):
//                 1. reset              -> pending cleared
//                 2. pedestrian_request -> pending set (wins over request_served)
//                 3. request_served     -> pending cleared
//                 4. otherwise          -> pending holds its value
//
//               Reset style: synchronous, active-high. This matches the
//               existing CrossFlow emergency_request_manager.
//////////////////////////////////////////////////////////////////////////////////

module pedestrian_request_manager (
    input  wire clk,                 // System clock
    input  wire reset,               // Synchronous active-high reset
    input  wire pedestrian_request,  // One-cycle pulse: new pedestrian request
    input  wire request_served,      // One-cycle pulse: pending request served

    output reg  pedestrian_pending   // HIGH while a request is waiting
);

    always @(posedge clk) begin
        if (reset) begin
            // Synchronous reset
            pedestrian_pending <= 1'b0;
        end
        else if (pedestrian_request) begin
            // New request: set pending. Placed before request_served so a
            // simultaneous request and service leaves pending HIGH.
            pedestrian_pending <= 1'b1;
        end
        else if (request_served) begin
            // Service confirmed with no new request: clear pending
            pedestrian_pending <= 1'b0;
        end
        // Otherwise: hold the current value (a flip-flop, not a latch)
    end

endmodule