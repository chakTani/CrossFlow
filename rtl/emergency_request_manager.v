`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : emergency_request_manager
// Description : Latches an emergency vehicle request, converts its direction
//               into the required traffic phase, and holds the request until
//               the emergency has been served.
//
//               Direction encoding (emergency_direction):
//                 2'b00 = North   2'b01 = South   2'b10 = East   2'b11 = West
//
//               Phase encoding (emergency_phase):
//                 1'b0 = North-South   1'b1 = East-West
//               The phase is simply emergency_direction[1]:
//                 N (00), S (01) -> bit1 = 0 -> North-South
//                 E (10), W (11) -> bit1 = 1 -> East-West
//
//               Handshake:
//                 emergency_ready = !emergency_pending || emergency_served
//                 A request is accepted only when emergency_valid AND
//                 emergency_ready are both high. The sender must hold
//                 emergency_valid and emergency_direction stable until accepted.
//
//               No queue, arbitration, traffic FSM, timer or light logic here.
//////////////////////////////////////////////////////////////////////////////////

module emergency_request_manager (
    input  wire       clk,                  // System clock
    input  wire       reset,                // Synchronous active-high reset
    input  wire       emergency_valid,      // Request valid
    input  wire [1:0] emergency_direction,  // 00=N, 01=S, 10=E, 11=W
    input  wire       emergency_served,     // Pending emergency has been served

    output wire       emergency_ready,      // Combinational handshake output
    output reg        emergency_pending,    // Registered: emergency pending
    output reg        emergency_phase       // Registered: 0 = NS, 1 = EW
);

    // Combinational handshake: ready when idle, or when the current
    // emergency is being served this cycle (allows back-to-back acceptance).
    assign emergency_ready = !emergency_pending || emergency_served;

    // A request is accepted only when valid and ready are both high.
    wire accept_request = emergency_valid && emergency_ready;

    // Sequential logic for the latched request
    always @(posedge clk) begin
        if (reset) begin
            // Synchronous reset
            emergency_pending <= 1'b0;
            emergency_phase   <= 1'b0;
        end
        else begin
            if (accept_request) begin
                // New request accepted (also covers served + new valid in the
                // same cycle: pending stays high, phase takes the new value)
                emergency_pending <= 1'b1;
                emergency_phase   <= emergency_direction[1];
            end
            else if (emergency_served) begin
                // Served with no new request accepted: clear pending.
                // emergency_phase is left unchanged; it is only meaningful
                // while emergency_pending is high.
                emergency_pending <= 1'b0;
            end
            // Otherwise: hold current values.
        end
    end

endmodule