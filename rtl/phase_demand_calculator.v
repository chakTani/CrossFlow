`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : phase_demand_calculator
// Description : Combinational calculation of phase demand for the North-South
//               and East-West phases.
//
//               Density encoding (per approach):
//                 2'b00 = Low       (0)
//                 2'b01 = Medium    (1)
//                 2'b10 = High      (2)
//                 2'b11 = Very High (3)
//
//               ns_demand = density_north + density_south
//               ew_demand = density_east  + density_west
//
//               Max value per phase = 3 + 3 = 6, which fits in 3 bits (0..7),
//               so no overflow is possible.
//////////////////////////////////////////////////////////////////////////////////

module phase_demand_calculator (
    input  wire [1:0] density_north,
    input  wire [1:0] density_south,
    input  wire [1:0] density_east,
    input  wire [1:0] density_west,

    output wire [2:0] ns_demand,
    output wire [2:0] ew_demand
);

    // Zero-extend each 2-bit density to 3 bits so the addition is performed
    // at the full output width and the carry is never truncated.
    wire [2:0] north_ext = {1'b0, density_north};
    wire [2:0] south_ext = {1'b0, density_south};
    wire [2:0] east_ext  = {1'b0, density_east};
    wire [2:0] west_ext  = {1'b0, density_west};

    // Phase demand = sum of the two opposing approaches (range 0 to 6)
    assign ns_demand = north_ext + south_ext;
    assign ew_demand = east_ext  + west_ext;

endmodule