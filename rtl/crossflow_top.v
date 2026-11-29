`timescale 1ns / 1ps
//==============================================================================
// Module  : crossflow_top
// Project : CrossFlow - FPGA adaptive traffic intersection management
// Target  : Verilog-2001, Xilinx Vivado 2018.2
//
// Purpose : Structural integration of the nine CrossFlow modules. This file
//           contains only instances and wires, plus one 2:1 demand multiplexer
//           feeding the green-time calculator. There are no registers here.
//
//   uart_rx -> uart_receiver -> traffic_parser --+--> phase_demand_calculator
//                                                |        |
//                                                |        v
//                                                |   phase_priority_selector
//                                                |
//                                                +--> emergency_request_manager
//
//   pedestrian_request -> pedestrian_request_manager
//
//   (selected / emergency) demand -> green_time_calculator -> traffic_fsm
//   traffic_fsm <-> timer_controller
//
// Phase encoding : 0 = North-South, 1 = East-West
// Light encoding : 2'b00 RED, 2'b01 YELLOW, 2'b10 GREEN
//==============================================================================
module crossflow_top #(
    parameter integer CLK_FREQ_HZ            = 50000000,
    parameter integer BAUD_RATE              = 9600,
    parameter [5:0]   YELLOW_DURATION        = 6'd3,    // seconds
    parameter [5:0]   ALL_RED_DURATION       = 6'd2,    // seconds
    parameter [5:0]   PED_WALK_DURATION      = 6'd10,   // seconds
    parameter [5:0]   PED_CLEARANCE_DURATION = 6'd8     // seconds
)(
    input  wire       clk,
    input  wire       reset,               // synchronous, active-high
    input  wire       uart_rx,
    input  wire       pedestrian_request,  // one-cycle pulse, synchronous to clk

    output wire [1:0] ns_light,
    output wire [1:0] ew_light,
    output wire       ped_walk,
    output wire       emergency_overflow
);

    //--------------------------------------------------------------------------
    // Internal connections
    //--------------------------------------------------------------------------
    // UART -> parser
    wire [7:0] uart_data;
    wire       uart_data_valid;

    // Parser outputs
    wire [1:0] density_north;
    wire [1:0] density_south;
    wire [1:0] density_east;
    wire [1:0] density_west;
    wire       density_update;              // unused at top level
    wire       parser_emergency_valid;
    wire [1:0] parser_emergency_direction;

    // Demand / priority
    wire [2:0] ns_demand;
    wire [2:0] ew_demand;
    wire       selected_phase;
    wire       last_served_phase;

    // Emergency manager <-> parser / FSM
    wire       emergency_ready;
    wire       emergency_pending;
    wire       emergency_phase;
    wire       emergency_ack;

    // Pedestrian manager <-> FSM
    wire       pedestrian_pending;
    wire       pedestrian_ack;

    // Green-time calculation
    wire       target_phase;                // phase about to be served
    wire [2:0] target_demand;
    wire [5:0] green_duration;
    wire       duration_valid;              // unused at top level

    // Timer <-> FSM
    wire       timer_start;
    wire [5:0] timer_duration;
    wire       timer_expired;
    wire       timer_active;                // unused at top level

    //--------------------------------------------------------------------------
    // A. Communication path
    //--------------------------------------------------------------------------
    uart_receiver #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_uart (
        .clk        (clk),
        .reset      (reset),
        .rx         (uart_rx),
        .data_out   (uart_data),
        .data_valid (uart_data_valid)
    );

    traffic_parser u_parser (
        .clk                 (clk),
        .reset               (reset),
        .data_in             (uart_data),
        .data_valid          (uart_data_valid),
        .emergency_ready     (emergency_ready),
        .north_density       (density_north),
        .south_density       (density_south),
        .east_density        (density_east),
        .west_density        (density_west),
        .density_update      (density_update),
        .emergency_valid     (parser_emergency_valid),
        .emergency_direction (parser_emergency_direction),
        .emergency_overflow  (emergency_overflow)
    );

    //--------------------------------------------------------------------------
    // B. Traffic density path
    //--------------------------------------------------------------------------
    phase_demand_calculator u_demand (
        .density_north (density_north),
        .density_south (density_south),
        .density_east  (density_east),
        .density_west  (density_west),
        .ns_demand     (ns_demand),
        .ew_demand     (ew_demand)
    );

    phase_priority_selector u_selector (
        .ns_demand         (ns_demand),
        .ew_demand         (ew_demand),
        .last_served_phase (last_served_phase),
        .selected_phase    (selected_phase)
    );

    //--------------------------------------------------------------------------
    // C. Emergency management
    //--------------------------------------------------------------------------
    emergency_request_manager u_emergency (
        .clk                 (clk),
        .reset               (reset),
        .emergency_valid     (parser_emergency_valid),
        .emergency_direction (parser_emergency_direction),
        .emergency_served    (emergency_ack),
        .emergency_ready     (emergency_ready),
        .emergency_pending   (emergency_pending),
        .emergency_phase     (emergency_phase)
    );

    //--------------------------------------------------------------------------
    // D. Pedestrian management
    //--------------------------------------------------------------------------
    pedestrian_request_manager u_pedestrian (
        .clk                (clk),
        .reset              (reset),
        .pedestrian_request (pedestrian_request),
        .request_served     (pedestrian_ack),
        .pedestrian_pending (pedestrian_pending)
    );

    //--------------------------------------------------------------------------
    // E. Green-time calculation
    //    The calculator is triggered by timer_expired and samples the demand
    //    of the phase the FSM will choose on that same clock edge:
    //    emergency phase if an emergency is pending, else the selected phase.
    //    (Same priority order the FSM uses in ALL_RED.)
    //--------------------------------------------------------------------------
    assign target_phase  = emergency_pending ? emergency_phase : selected_phase;
    assign target_demand = target_phase ? ew_demand : ns_demand;

    green_time_calculator u_green (
        .clk            (clk),
        .reset          (reset),
        .phase_demand   (target_demand),
        .calculate      (timer_expired),
        .green_duration (green_duration),
        .duration_valid (duration_valid)
    );

    //--------------------------------------------------------------------------
    // F. Timer and FSM
    //--------------------------------------------------------------------------
    timer_controller #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_timer (
        .clk              (clk),
        .reset            (reset),
        .start_timer      (timer_start),
        .duration_seconds (timer_duration),
        .timer_expired    (timer_expired),
        .timer_active     (timer_active)
    );

    traffic_fsm #(
        .YELLOW_DURATION        (YELLOW_DURATION),
        .ALL_RED_DURATION       (ALL_RED_DURATION),
        .PED_WALK_DURATION      (PED_WALK_DURATION),
        .PED_CLEARANCE_DURATION (PED_CLEARANCE_DURATION)
    ) u_fsm (
        .clk                (clk),
        .reset              (reset),
        .timer_expired      (timer_expired),
        .emergency_pending  (emergency_pending),
        .emergency_phase    (emergency_phase),
        .pedestrian_pending (pedestrian_pending),
        .selected_phase     (selected_phase),
        .green_duration     (green_duration),
        .ns_light           (ns_light),         // G. direct to top-level
        .ew_light           (ew_light),
        .ped_walk           (ped_walk),
        .timer_start        (timer_start),
        .timer_duration     (timer_duration),
        .emergency_ack      (emergency_ack),
        .pedestrian_ack     (pedestrian_ack),
        .last_served_phase  (last_served_phase)
    );

endmodule