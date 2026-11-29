`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_traffic_fsm
// Description : Self-checking testbench for traffic_fsm, integrated with the
//               real timer_controller, request managers and priority selector.
//
//   Clock 10 ns. CLK_FREQ_HZ = 4, so 1 "second" = 4 clock cycles.
//   Durations: green 2 s, yellow 1 s, all-red 1 s, walk 2 s, clearance 1 s.
//   Each state lasts duration*4 + 2 cycles (startup ALL_RED: one more).
//
//   Stimulus is driven on the falling edge. A background monitor samples on
//   every rising edge (pre-edge values) and checks in every cycle:
//     - output table per state, no unsafe light combinations
//     - only legal state transitions (no green-to-green)
//     - exact state length = programmed duration
//     - timer_start: one 1-cycle pulse per state entry, correct duration
//     - acknowledge pulses: one cycle, at the start of the granted state
//   Directed scenarios check the sequencing and priority outcomes.
//////////////////////////////////////////////////////////////////////////////////

module tb_traffic_fsm;

    localparam integer TB_CLK_FREQ = 4;
    localparam integer TIMEOUT     = 100;

    localparam [5:0] T_GREEN  = 6'd2;
    localparam [5:0] T_YELLOW = 6'd1;
    localparam [5:0] T_ALL_RED= 6'd1;
    localparam [5:0] T_WALK   = 6'd2;
    localparam [5:0] T_CLEAR  = 6'd1;

    localparam [1:0] RED = 2'b00;
    localparam [1:0] YEL = 2'b01;
    localparam [1:0] GRN = 2'b10;

    // State codes (mirror traffic_fsm localparams)
    localparam [2:0] S_NS_GREEN      = 3'd0;
    localparam [2:0] S_NS_YELLOW     = 3'd1;
    localparam [2:0] S_ALL_RED       = 3'd2;
    localparam [2:0] S_EW_GREEN      = 3'd3;
    localparam [2:0] S_EW_YELLOW     = 3'd4;
    localparam [2:0] S_PED_WALK      = 3'd5;
    localparam [2:0] S_PED_CLEARANCE = 3'd6;

    // Stimulus
    reg        clk;
    reg        reset;
    reg  [5:0] green_duration;
    reg  [2:0] ns_demand_tb;
    reg  [2:0] ew_demand_tb;
    reg        emergency_valid;
    reg  [1:0] emergency_direction;
    reg        pedestrian_request;

    // Interconnect
    wire       timer_expired, timer_active;
    wire       emergency_ready, emergency_pending, emergency_phase;
    wire       pedestrian_pending;
    wire       selected_phase;
    wire [1:0] ns_light, ew_light;
    wire       ped_walk;
    wire       timer_start;
    wire [5:0] timer_duration;
    wire       emergency_ack, pedestrian_ack;
    wire       last_served_phase;

    // Counters
    integer total_tests, passed_tests, failed_tests;

    // ------------------------------------------------------------------
    // Device under test and supporting CrossFlow modules
    // ------------------------------------------------------------------
    traffic_fsm #(
        .YELLOW_DURATION        (T_YELLOW),
        .ALL_RED_DURATION       (T_ALL_RED),
        .PED_WALK_DURATION      (T_WALK),
        .PED_CLEARANCE_DURATION (T_CLEAR)
    ) dut (
        .clk                (clk),
        .reset              (reset),
        .timer_expired      (timer_expired),
        .emergency_pending  (emergency_pending),
        .emergency_phase    (emergency_phase),
        .pedestrian_pending (pedestrian_pending),
        .selected_phase     (selected_phase),
        .green_duration     (green_duration),
        .ns_light           (ns_light),
        .ew_light           (ew_light),
        .ped_walk           (ped_walk),
        .timer_start        (timer_start),
        .timer_duration     (timer_duration),
        .emergency_ack      (emergency_ack),
        .pedestrian_ack     (pedestrian_ack),
        .last_served_phase  (last_served_phase)
    );

    timer_controller #(.CLK_FREQ_HZ(TB_CLK_FREQ)) u_timer (
        .clk              (clk),
        .reset            (reset),
        .start_timer      (timer_start),
        .duration_seconds (timer_duration),
        .timer_expired    (timer_expired),
        .timer_active     (timer_active)
    );

    emergency_request_manager u_emerg (
        .clk                 (clk),
        .reset               (reset),
        .emergency_valid     (emergency_valid),
        .emergency_direction (emergency_direction),
        .emergency_served    (emergency_ack),
        .emergency_ready     (emergency_ready),
        .emergency_pending   (emergency_pending),
        .emergency_phase     (emergency_phase)
    );

    pedestrian_request_manager u_ped (
        .clk                (clk),
        .reset              (reset),
        .pedestrian_request (pedestrian_request),
        .request_served     (pedestrian_ack),
        .pedestrian_pending (pedestrian_pending)
    );

    phase_priority_selector u_sel (
        .ns_demand         (ns_demand_tb),
        .ew_demand         (ew_demand_tb),
        .last_served_phase (last_served_phase),
        .selected_phase    (selected_phase)
    );

    // Clock: 10 ns period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Watchdog
    initial begin
        #200000;
        $display("FAIL: watchdog timeout");
        $finish;
    end

    // ------------------------------------------------------------------
    // Background monitor (samples pre-edge values at every rising edge)
    // ------------------------------------------------------------------
    integer viol_safe, viol_out, viol_trans, viol_len;
    integer viol_timer, viol_dur, viol_ack;
    integer visits_checked, emerg_acks, ped_acks;
    integer seen [0:6];
    integer idx;

    reg [2:0] cur_s, mon_prev_s;
    reg       mon_have_prev, mon_first;
    integer   mon_visit_len, mon_pulses, exp_len;
    reg [5:0] exp_dur;
    reg       start_prev, eack_prev, pack_prev, legal;
    reg [1:0] e_ns, e_ew;
    reg       e_p;

    always @(posedge clk) begin
        cur_s = dut.state;

        if (reset) begin
            // Reset: discard partial visit tracking
            mon_have_prev = 1'b0;
            mon_visit_len = 0;
            mon_pulses    = 0;
            mon_first     = 1'b1;   // next visit is the startup ALL_RED
            start_prev    = 1'b0;
            eack_prev     = 1'b0;
            pack_prev     = 1'b0;
        end
        else begin
            // A state change completes the previous visit
            if (mon_have_prev && (cur_s !== mon_prev_s)) begin
                visits_checked = visits_checked + 1;

                if (mon_pulses != 1) begin
                    viol_timer = viol_timer + 1;
                    $display("MON [%0t]: state %0d had %0d timer_start pulses",
                             $time, mon_prev_s, mon_pulses);
                end
                if (mon_visit_len != exp_len) begin
                    viol_len = viol_len + 1;
                    $display("MON [%0t]: state %0d lasted %0d cycles, expected %0d",
                             $time, mon_prev_s, mon_visit_len, exp_len);
                end

                legal =
                    ((mon_prev_s == S_NS_GREEN)  && (cur_s == S_NS_YELLOW)) ||
                    ((mon_prev_s == S_NS_YELLOW) && (cur_s == S_ALL_RED))   ||
                    ((mon_prev_s == S_EW_GREEN)  && (cur_s == S_EW_YELLOW)) ||
                    ((mon_prev_s == S_EW_YELLOW) && (cur_s == S_ALL_RED))   ||
                    ((mon_prev_s == S_ALL_RED)   && ((cur_s == S_NS_GREEN) ||
                                                     (cur_s == S_EW_GREEN) ||
                                                     (cur_s == S_PED_WALK))) ||
                    ((mon_prev_s == S_PED_WALK)  && (cur_s == S_PED_CLEARANCE)) ||
                    ((mon_prev_s == S_PED_CLEARANCE) && (cur_s == S_ALL_RED));
                if (!legal) begin
                    viol_trans = viol_trans + 1;
                    $display("MON [%0t]: illegal transition %0d -> %0d",
                             $time, mon_prev_s, cur_s);
                end

                mon_first     = 1'b0;
                mon_visit_len = 0;
                mon_pulses    = 0;
            end

            mon_have_prev = 1'b1;
            mon_prev_s    = cur_s;
            mon_visit_len = mon_visit_len + 1;

            // First sample of a visit: latch the expected duration and length
            if (mon_visit_len == 1) begin
                case (cur_s)
                    S_NS_GREEN, S_EW_GREEN:     exp_dur = green_duration;
                    S_NS_YELLOW, S_EW_YELLOW:   exp_dur = T_YELLOW;
                    S_ALL_RED:                  exp_dur = T_ALL_RED;
                    S_PED_WALK:                 exp_dur = T_WALK;
                    default:                    exp_dur = T_CLEAR;
                endcase
                exp_len = exp_dur * TB_CLK_FREQ + 2 + (mon_first ? 1 : 0);
                if (cur_s <= 3'd6)
                    seen[cur_s] = seen[cur_s] + 1;
                // Non-startup states must pulse timer_start in their first cycle
                if (!mon_first && (timer_start !== 1'b1)) begin
                    viol_timer = viol_timer + 1;
                    $display("MON [%0t]: no timer_start in first cycle of state %0d",
                             $time, cur_s);
                end
            end

            // timer_start: width and duration
            if (timer_start === 1'b1) begin
                mon_pulses = mon_pulses + 1;
                if (start_prev) begin
                    viol_timer = viol_timer + 1;
                    $display("MON [%0t]: timer_start longer than one cycle", $time);
                end
                if (timer_duration !== exp_dur) begin
                    viol_dur = viol_dur + 1;
                    $display("MON [%0t]: timer_duration %0d, expected %0d (state %0d)",
                             $time, timer_duration, exp_dur, cur_s);
                end
            end
            else if (timer_start !== 1'b0) begin
                viol_timer = viol_timer + 1;
            end
            start_prev = (timer_start === 1'b1);

            // Output table and safety
            case (cur_s)
                S_NS_GREEN:      begin e_ns = GRN; e_ew = RED; e_p = 1'b0; end
                S_NS_YELLOW:     begin e_ns = YEL; e_ew = RED; e_p = 1'b0; end
                S_EW_GREEN:      begin e_ns = RED; e_ew = GRN; e_p = 1'b0; end
                S_EW_YELLOW:     begin e_ns = RED; e_ew = YEL; e_p = 1'b0; end
                S_PED_WALK:      begin e_ns = RED; e_ew = RED; e_p = 1'b1; end
                default:         begin e_ns = RED; e_ew = RED; e_p = 1'b0; end
            endcase
            if ((ns_light !== e_ns) || (ew_light !== e_ew) || (ped_walk !== e_p)) begin
                viol_out = viol_out + 1;
                $display("MON [%0t]: output mismatch in state %0d", $time, cur_s);
            end
            if (!((ns_light === RED) || (ew_light === RED)) ||
                (ped_walk && ((ns_light !== RED) || (ew_light !== RED)))) begin
                viol_safe = viol_safe + 1;
                $display("MON [%0t]: UNSAFE light combination", $time);
            end

            // Emergency acknowledge
            if (emergency_ack === 1'b1) begin
                emerg_acks = emerg_acks + 1;
                if (eack_prev || (mon_visit_len != 1) ||
                    (emergency_pending !== 1'b1) ||
                    !(((cur_s == S_NS_GREEN) && (emergency_phase === 1'b0)) ||
                      ((cur_s == S_EW_GREEN) && (emergency_phase === 1'b1)))) begin
                    viol_ack = viol_ack + 1;
                    $display("MON [%0t]: bad emergency_ack", $time);
                end
            end
            else if (emergency_ack !== 1'b0) viol_ack = viol_ack + 1;
            eack_prev = (emergency_ack === 1'b1);

            // Pedestrian acknowledge
            if (pedestrian_ack === 1'b1) begin
                ped_acks = ped_acks + 1;
                if (pack_prev || (mon_visit_len != 1) ||
                    (pedestrian_pending !== 1'b1) || (cur_s != S_PED_WALK)) begin
                    viol_ack = viol_ack + 1;
                    $display("MON [%0t]: bad pedestrian_ack", $time);
                end
            end
            else if (pedestrian_ack !== 1'b0) viol_ack = viol_ack + 1;
            pack_prev = (pedestrian_ack === 1'b1);
        end
    end

    // ------------------------------------------------------------------
    // Helper tasks
    // ------------------------------------------------------------------
    task check;
        input            cond;
        input [8*56-1:0] name;
        begin
            total_tests = total_tests + 1;
            if (cond) begin
                passed_tests = passed_tests + 1;
                $display("PASS [%0t]: %0s", $time, name);
            end else begin
                failed_tests = failed_tests + 1;
                $display("FAIL [%0t]: %0s", $time, name);
            end
        end
    endtask

    // Wait (on falling edges) until the state changes, then check it.
    // Returns on the falling edge in the first cycle of the new state.
    task expect_next;
        input [2:0]      exp_s;
        input [8*56-1:0] name;
        reg   [2:0]      start_s;
        integer          k;
        begin
            start_s = dut.state;
            k = 0;
            while ((dut.state === start_s) && (k < TIMEOUT)) begin
                @(negedge clk);
                k = k + 1;
            end
            check((dut.state === exp_s) && (k < TIMEOUT), name);
        end
    endtask

    // One-cycle request pulses, applied at the current falling edge
    task ped_req;
        begin
            pedestrian_request = 1'b1;
            @(negedge clk);
            pedestrian_request = 1'b0;
        end
    endtask

    task emerg_req;
        input [1:0] dir;
        begin
            emergency_valid     = 1'b1;
            emergency_direction = dir;
            @(negedge clk);
            emergency_valid     = 1'b0;
        end
    endtask

    task both_req;
        input [1:0] dir;
        begin
            emergency_valid     = 1'b1;
            emergency_direction = dir;
            pedestrian_request  = 1'b1;
            @(negedge clk);
            emergency_valid     = 1'b0;
            pedestrian_request  = 1'b0;
        end
    endtask

    // ------------------------------------------------------------------
    // Main test sequence
    // ------------------------------------------------------------------
    initial begin
        total_tests = 0; passed_tests = 0; failed_tests = 0;
        viol_safe = 0; viol_out = 0; viol_trans = 0; viol_len = 0;
        viol_timer = 0; viol_dur = 0; viol_ack = 0;
        visits_checked = 0; emerg_acks = 0; ped_acks = 0;
        for (idx = 0; idx < 7; idx = idx + 1) seen[idx] = 0;

        reset               = 1'b1;
        green_duration      = T_GREEN;
        ns_demand_tb        = 3'd5;     // NS-heavy initially
        ew_demand_tb        = 3'd1;
        emergency_valid     = 1'b0;
        emergency_direction = 2'b00;
        pedestrian_request  = 1'b0;

        $display("==================================================");
        $display(" CrossFlow: tb_traffic_fsm started");
        $display("==================================================");

        // ---- T1: reset state ----
        $display("--- T1: Reset state ---");
        repeat (3) @(negedge clk);
        check(dut.state === S_ALL_RED,                    "T1 reset: state ALL_RED");
        check((ns_light === RED) && (ew_light === RED),   "T1 reset: NS and EW RED");
        check(ped_walk === 1'b0,                          "T1 reset: DON'T WALK");
        check((emergency_ack === 1'b0) && (pedestrian_ack === 1'b0),
                                                          "T1 reset: acknowledges cleared");
        check(timer_start === 1'b0,                       "T1 reset: timer_start low");
        check(timer_active === 1'b0,                      "T1 reset: timer inactive");

        // ---- T2: startup clearance, request during startup ----
        $display("--- T2: Startup ALL_RED clearance ---");
        reset = 1'b0;                      // released
        @(negedge clk);
        ped_req;                           // pedestrian request during startup
        check((dut.state === S_ALL_RED) && (pedestrian_pending === 1'b1),
                                           "T2 request waits during startup ALL_RED");

        // ---- T3: pedestrian service with no emergency ----
        $display("--- T3: Pedestrian service ---");
        expect_next(S_PED_WALK, "T3 ALL_RED -> PED_WALK after startup");
        check(pedestrian_ack === 1'b1,                    "T3 ped ack on first PED_WALK cycle");
        check(timer_start === 1'b1,                       "T3 timer_start on PED_WALK entry");
        check(timer_duration === T_WALK,                  "T3 PED_WALK duration loaded");
        check((ped_walk === 1'b1) && (ns_light === RED) && (ew_light === RED),
                                                          "T3 WALK with both vehicle RED");
        @(negedge clk);
        check((pedestrian_ack === 1'b0) && (timer_start === 1'b0),
                                                          "T3 ack and timer_start are 1-cycle");
        check(pedestrian_pending === 1'b0,                "T3 request cleared after ack");
        expect_next(S_PED_CLEARANCE, "T3 PED_WALK -> PED_CLEARANCE");
        check((ped_walk === 1'b0) && (ns_light === RED) && (ew_light === RED),
                                                          "T3 clearance: DON'T WALK, all RED");
        expect_next(S_ALL_RED, "T3 PED_CLEARANCE -> ALL_RED");

        // ---- T4: normal selection NS, sequence NS_GREEN -> NS_YELLOW -> ALL_RED ----
        $display("--- T4: Normal NS phase ---");
        expect_next(S_NS_GREEN, "T4 ALL_RED -> NS_GREEN (NS demand higher)");
        check((ns_light === GRN) && (ew_light === RED),   "T4 NS GREEN, EW RED");
        check((emergency_ack === 1'b0) && (pedestrian_ack === 1'b0),
                                                          "T4 no acknowledge for normal service");
        check(timer_duration === T_GREEN,                 "T4 green duration loaded");
        expect_next(S_NS_YELLOW, "T4 NS_GREEN -> NS_YELLOW");
        check((ns_light === YEL) && (ew_light === RED),   "T4 NS YELLOW, EW RED");
        expect_next(S_ALL_RED,   "T4 NS_YELLOW -> ALL_RED");

        // ---- T5: normal selection EW, sequence EW_GREEN -> EW_YELLOW -> ALL_RED ----
        $display("--- T5: Normal EW phase ---");
        ns_demand_tb = 3'd2;
        ew_demand_tb = 3'd6;
        expect_next(S_EW_GREEN,  "T5 ALL_RED -> EW_GREEN (EW demand higher)");
        check((ns_light === RED) && (ew_light === GRN),   "T5 EW GREEN, NS RED");
        expect_next(S_EW_YELLOW, "T5 EW_GREEN -> EW_YELLOW");
        check((ns_light === RED) && (ew_light === YEL),   "T5 EW YELLOW, NS RED");
        expect_next(S_ALL_RED,   "T5 EW_YELLOW -> ALL_RED");

        // ---- T6: tie alternates using last_served_phase ----
        $display("--- T6: Tie-break ---");
        ns_demand_tb = 3'd3;
        ew_demand_tb = 3'd3;
        check(last_served_phase === 1'b1,                 "T6 last served phase is EW");
        expect_next(S_NS_GREEN,  "T6 tie after EW -> NS_GREEN");

        // ---- T7: EW emergency during NS_GREEN, must not interrupt ----
        $display("--- T7: EW emergency (NS demand higher) ---");
        ns_demand_tb = 3'd6;
        ew_demand_tb = 3'd0;
        emerg_req(2'b10);                  // East
        check((dut.state === S_NS_GREEN) && (emergency_pending === 1'b1) &&
              (emergency_phase === 1'b1),  "T7 emergency waits, green not interrupted");
        expect_next(S_NS_YELLOW, "T7 NS_GREEN -> NS_YELLOW first");
        expect_next(S_ALL_RED,   "T7 NS_YELLOW -> ALL_RED (no bypass)");
        expect_next(S_EW_GREEN,  "T7 emergency EW selected over NS demand");
        check((emergency_ack === 1'b1) && (pedestrian_ack === 1'b0),
                                                          "T7 emergency ack at green start");
        @(negedge clk);
        check((emergency_ack === 1'b0) && (emergency_pending === 1'b0),
                                                          "T7 ack 1-cycle, request cleared");
        expect_next(S_EW_YELLOW, "T7 EW_GREEN -> EW_YELLOW");
        expect_next(S_ALL_RED,   "T7 EW_YELLOW -> ALL_RED");

        // ---- T8: NS emergency arriving during ALL_RED ----
        $display("--- T8: NS emergency (EW demand higher) ---");
        ns_demand_tb = 3'd0;
        ew_demand_tb = 3'd6;
        emerg_req(2'b00);                  // North
        expect_next(S_NS_GREEN,  "T8 emergency NS selected over EW demand");
        check(emergency_ack === 1'b1,                     "T8 emergency ack at green start");
        expect_next(S_NS_YELLOW, "T8 NS_GREEN -> NS_YELLOW");
        expect_next(S_ALL_RED,   "T8 NS_YELLOW -> ALL_RED");
        check((emerg_acks == 2) && (ped_acks == 1),       "T8 ack counts: 2 emergency, 1 ped");

        // ---- T9: simultaneous emergency and pedestrian request ----
        $display("--- T9: Simultaneous emergency + pedestrian ---");
        ns_demand_tb = 3'd6;
        ew_demand_tb = 3'd0;
        both_req(2'b11);                   // West emergency + pedestrian
        expect_next(S_EW_GREEN,  "T9 emergency served before pedestrian");
        check((emergency_ack === 1'b1) && (pedestrian_ack === 1'b0),
                                                          "T9 only emergency acknowledged");
        check(pedestrian_pending === 1'b1,                "T9 pedestrian still pending");
        expect_next(S_EW_YELLOW, "T9 EW_GREEN -> EW_YELLOW");
        expect_next(S_ALL_RED,   "T9 EW_YELLOW -> ALL_RED");
        expect_next(S_PED_WALK,  "T9 pending pedestrian served next");
        check((pedestrian_ack === 1'b1) && (emergency_ack === 1'b0),
                                                          "T9 ped ack at PED_WALK start");

        // ---- T10: emergency cannot interrupt PED_WALK; ped request deferred ----
        $display("--- T10: PED_WALK not interrupted ---");
        @(negedge clk);                    // past the ack cycle
        ped_req;                           // new request during crossing
        emerg_req(2'b00);                  // NS emergency during crossing
        check((dut.state === S_PED_WALK) && (pedestrian_pending === 1'b1) &&
              (emergency_pending === 1'b1) && (emergency_phase === 1'b0) &&
              (ped_walk === 1'b1),         "T10 PED_WALK continues, both pending");
        expect_next(S_PED_CLEARANCE, "T10 PED_WALK ends normally");
        expect_next(S_ALL_RED,       "T10 clearance -> ALL_RED (no green)");
        expect_next(S_NS_GREEN,      "T10 emergency beats deferred pedestrian");
        check((emergency_ack === 1'b1) && (pedestrian_ack === 1'b0),
                                                          "T10 only emergency acknowledged");
        check(pedestrian_pending === 1'b1,                "T10 pedestrian request kept");
        expect_next(S_NS_YELLOW, "T10 NS_GREEN -> NS_YELLOW");
        expect_next(S_ALL_RED,   "T10 NS_YELLOW -> ALL_RED");
        expect_next(S_PED_WALK,  "T10 deferred pedestrian crossing served");
        check(pedestrian_ack === 1'b1,                    "T10 deferred ped ack at start");

        // ---- T11: emergency cannot interrupt PED_CLEARANCE ----
        $display("--- T11: PED_CLEARANCE not interrupted ---");
        expect_next(S_PED_CLEARANCE, "T11 PED_WALK -> PED_CLEARANCE");
        emerg_req(2'b10);                  // East emergency
        check((dut.state === S_PED_CLEARANCE) && (emergency_pending === 1'b1) &&
              (ped_walk === 1'b0),         "T11 clearance continues, emergency waits");
        expect_next(S_ALL_RED,   "T11 clearance -> ALL_RED (no green)");
        expect_next(S_EW_GREEN,  "T11 emergency EW served after ALL_RED");
        check(emergency_ack === 1'b1,                     "T11 emergency ack at green start");
        expect_next(S_EW_YELLOW, "T11 EW_GREEN -> EW_YELLOW");
        expect_next(S_ALL_RED,   "T11 EW_YELLOW -> ALL_RED");
        check((emerg_acks == 5) && (ped_acks == 3),
                                                          "T11 ack totals: 5 emergency, 3 ped");

        // ---- T12: normal selection with no requests ----
        $display("--- T12: Normal selection, no requests ---");
        ns_demand_tb = 3'd4;
        ew_demand_tb = 3'd2;
        check((emergency_pending === 1'b0) && (pedestrian_pending === 1'b0),
                                                          "T12 no pending requests");
        expect_next(S_NS_GREEN,  "T12 selector choice NS served");
        check((emergency_ack === 1'b0) && (pedestrian_ack === 1'b0),
                                                          "T12 no acknowledge pulses");

        // ---- T13: reset in the middle of operation ----
        $display("--- T13: Reset during operation ---");
        @(negedge clk);
        @(negedge clk);
        reset = 1'b1;
        @(negedge clk);
        check(dut.state === S_ALL_RED,                    "T13 reset forces ALL_RED");
        check((ns_light === RED) && (ew_light === RED) && (ped_walk === 1'b0),
                                                          "T13 reset: all RED, DON'T WALK");
        check((emergency_ack === 1'b0) && (pedestrian_ack === 1'b0) &&
              (timer_start === 1'b0) && (timer_active === 1'b0),
                                                          "T13 reset: pulses and timer cleared");
        @(negedge clk);
        reset = 1'b0;
        expect_next(S_NS_GREEN,  "T13 service only after startup ALL_RED");

        // ---- Monitor results ----
        @(negedge clk);
        $display("--- Monitor results (%0d completed state visits) ---", visits_checked);
        check(viol_safe  == 0, "No unsafe light combination in any cycle");
        check(viol_out   == 0, "Outputs match state table in every cycle");
        check(viol_trans == 0, "Only legal transitions (no green-to-green)");
        check(viol_len   == 0, "Every state lasted its programmed duration");
        check(viol_timer == 0, "timer_start: one 1-cycle pulse per state entry");
        check(viol_dur   == 0, "timer_duration correct at every state entry");
        check(viol_ack   == 0, "Acknowledges: 1 cycle, at start of granted state");
        check(visits_checked >= 25, "Monitor observed enough state visits");
        check((seen[0] > 0) && (seen[1] > 0) && (seen[2] > 0) && (seen[3] > 0) &&
              (seen[4] > 0) && (seen[5] > 0) && (seen[6] > 0),
                                                          "All seven states were visited");

        // ---- Summary ----
        $display("==================================================");
        $display(" TEST SUMMARY");
        $display("   Total tests  : %0d", total_tests);
        $display("   Passed tests : %0d", passed_tests);
        $display("   Failed tests : %0d", failed_tests);
        if (failed_tests == 0)
            $display("   RESULT       : ALL TESTS PASSED");
        else
            $display("   RESULT       : SOME TESTS FAILED");
        $display("==================================================");

        $finish;
    end

endmodule