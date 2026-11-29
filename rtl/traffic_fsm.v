`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Project     : CrossFlow - FPGA-Based Adaptive Traffic Intersection Management
// Module      : traffic_fsm
// Description : Moore FSM controlling the intersection signals.
//
//   Vehicle sequence : NS_GREEN -> NS_YELLOW -> ALL_RED
//                      EW_GREEN -> EW_YELLOW -> ALL_RED
//   Pedestrian       : ALL_RED -> PED_WALK -> PED_CLEARANCE -> ALL_RED
//   Only ALL_RED starts a new service, and only after its own timer expires.
//   Arbitration priority in ALL_RED:
//       1) emergency pending  2) pedestrian pending  3) selected_phase
//
//   Light encoding : 2'b00 RED, 2'b01 YELLOW, 2'b10 GREEN
//   Phase encoding : 1'b0 = NS, 1'b1 = EW
//   Reset          : synchronous, active-high (same as other CrossFlow modules)
//
//   Connections to existing modules:
//     timer_start       -> timer_controller.start_timer
//     timer_duration    -> timer_controller.duration_seconds
//     timer_expired     <- timer_controller.timer_expired
//     emergency_ack     -> emergency_request_manager.emergency_served
//     emergency_pending <- emergency_request_manager.emergency_pending
//     emergency_phase   <- emergency_request_manager.emergency_phase
//     pedestrian_ack    -> pedestrian_request_manager.request_served
//     pedestrian_pending<- pedestrian_request_manager.pedestrian_pending
//     selected_phase    <- phase_priority_selector.selected_phase
//     last_served_phase -> phase_priority_selector.last_served_phase
//////////////////////////////////////////////////////////////////////////////////

module traffic_fsm #(
    parameter [5:0] YELLOW_DURATION        = 6'd3,   // seconds
    parameter [5:0] ALL_RED_DURATION       = 6'd2,   // seconds
    parameter [5:0] PED_WALK_DURATION      = 6'd10,  // seconds
    parameter [5:0] PED_CLEARANCE_DURATION = 6'd8    // seconds
)(
    input  wire       clk,
    input  wire       reset,               // synchronous, active-high

    // From timer_controller
    input  wire       timer_expired,       // one-cycle pulse

    // From request managers / selector
    input  wire       emergency_pending,
    input  wire       emergency_phase,     // 0 = NS, 1 = EW
    input  wire       pedestrian_pending,
    input  wire       selected_phase,      // 0 = NS, 1 = EW

    // Green duration in whole seconds (valid 1..30, hold stable at green entry)
    input  wire [5:0] green_duration,

    // Signal outputs (Moore, decoded from state)
    output reg  [1:0] ns_light,
    output reg  [1:0] ew_light,
    output reg        ped_walk,            // 1 = WALK, 0 = DON'T WALK

    // Timer control
    output reg        timer_start,         // exactly one cycle per state entry
    output reg  [5:0] timer_duration,      // seconds, valid while in the state

    // Acknowledge pulses (one cycle, first cycle of the granted state)
    output reg        emergency_ack,
    output reg        pedestrian_ack,

    // Last vehicle phase served (for phase_priority_selector)
    output reg        last_served_phase
);

    // ------------------------------------------------------------------
    // Encodings
    // ------------------------------------------------------------------
    localparam [1:0] LIGHT_RED    = 2'b00;
    localparam [1:0] LIGHT_YELLOW = 2'b01;
    localparam [1:0] LIGHT_GREEN  = 2'b10;

    localparam [2:0] NS_GREEN      = 3'd0;
    localparam [2:0] NS_YELLOW     = 3'd1;
    localparam [2:0] ALL_RED       = 3'd2;
    localparam [2:0] EW_GREEN      = 3'd3;
    localparam [2:0] EW_YELLOW     = 3'd4;
    localparam [2:0] PED_WALK      = 3'd5;
    localparam [2:0] PED_CLEARANCE = 3'd6;

    reg [2:0] state;
    reg [2:0] next_state;
    reg       startup_pending;   // forces a timer_start after reset release

    // Timer accepts 1..30 s; protect against an accidental 0 from the input
    wire [5:0] green_duration_safe =
               (green_duration == 6'd0) ? 6'd1 : green_duration;

    // ------------------------------------------------------------------
    // Arbitration decisions (only possible in ALL_RED on timer expiry)
    // ------------------------------------------------------------------
    wire all_red_decide   = (state == ALL_RED) && timer_expired;
    wire grant_emergency  = all_red_decide && emergency_pending;
    wire grant_pedestrian = all_red_decide && !emergency_pending
                                           && pedestrian_pending;

    // ------------------------------------------------------------------
    // Moore outputs: lights and pedestrian signal (defaults avoid latches)
    // ------------------------------------------------------------------
    always @(*) begin
        ns_light = LIGHT_RED;
        ew_light = LIGHT_RED;
        ped_walk = 1'b0;
        case (state)
            NS_GREEN:  ns_light = LIGHT_GREEN;
            NS_YELLOW: ns_light = LIGHT_YELLOW;
            EW_GREEN:  ew_light = LIGHT_GREEN;
            EW_YELLOW: ew_light = LIGHT_YELLOW;
            PED_WALK:  ped_walk = 1'b1;
            default:   ;   // ALL_RED, PED_CLEARANCE, illegal codes: all red
        endcase
    end

    // ------------------------------------------------------------------
    // Timer duration for the current state
    // ------------------------------------------------------------------
    always @(*) begin
        timer_duration = ALL_RED_DURATION;
        case (state)
            NS_GREEN,  EW_GREEN:   timer_duration = green_duration_safe;
            NS_YELLOW, EW_YELLOW:  timer_duration = YELLOW_DURATION;
            ALL_RED:               timer_duration = ALL_RED_DURATION;
            PED_WALK:              timer_duration = PED_WALK_DURATION;
            PED_CLEARANCE:         timer_duration = PED_CLEARANCE_DURATION;
            default:               timer_duration = ALL_RED_DURATION;
        endcase
    end

    // ------------------------------------------------------------------
    // Next-state logic
    // ------------------------------------------------------------------
    always @(*) begin
        next_state = state;
        case (state)
            NS_GREEN:      if (timer_expired) next_state = NS_YELLOW;
            NS_YELLOW:     if (timer_expired) next_state = ALL_RED;
            EW_GREEN:      if (timer_expired) next_state = EW_YELLOW;
            EW_YELLOW:     if (timer_expired) next_state = ALL_RED;
            PED_WALK:      if (timer_expired) next_state = PED_CLEARANCE;
            PED_CLEARANCE: if (timer_expired) next_state = ALL_RED;
            ALL_RED: begin
                if (timer_expired) begin
                    if (emergency_pending)
                        next_state = emergency_phase ? EW_GREEN : NS_GREEN;
                    else if (pedestrian_pending)
                        next_state = PED_WALK;
                    else
                        next_state = selected_phase ? EW_GREEN : NS_GREEN;
                end
            end
            default:       next_state = ALL_RED;   // illegal code recovery
        endcase
    end

    // ------------------------------------------------------------------
    // Sequential logic
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (reset) begin
            state             <= ALL_RED;
            startup_pending   <= 1'b1;   // start the ALL_RED timer after release
            timer_start       <= 1'b0;
            emergency_ack     <= 1'b0;
            pedestrian_ack    <= 1'b0;
            last_served_phase <= 1'b0;
        end
        else begin
            state           <= next_state;
            startup_pending <= 1'b0;

            // High for the first cycle of every state entry (every transition
            // changes state), and for the first cycle after reset release.
            timer_start <= (next_state != state) | startup_pending;

            // Acknowledges: registered with the transition, so they are high
            // in the first cycle of the granted state and exactly one cycle wide.
            emergency_ack  <= grant_emergency;
            pedestrian_ack <= grant_pedestrian;

            // Remember the last vehicle phase whose green began
            if (next_state == NS_GREEN)
                last_served_phase <= 1'b0;
            else if (next_state == EW_GREEN)
                last_served_phase <= 1'b1;
        end
    end

endmodule