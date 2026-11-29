`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_emergency_request_manager
// Description : Self-checking testbench for emergency_request_manager.
//
//               Timing scheme (clock period 10 ns):
//                 - Inputs are driven on the falling clock edge (safe, away
//                   from the active rising edge).
//                 - emergency_ready (combinational) is checked 1 ns after the
//                   inputs change, before the rising edge.
//                 - Registered outputs are checked 1 ns after the rising edge.
//
//               Every individual comparison uses === and counts as one check.
//////////////////////////////////////////////////////////////////////////////////

module tb_emergency_request_manager;

    // DUT inputs
    reg        clk;
    reg        reset;
    reg        emergency_valid;
    reg  [1:0] emergency_direction;
    reg        emergency_served;

    // DUT outputs
    wire       emergency_ready;
    wire       emergency_pending;
    wire       emergency_phase;

    // Direction codes
    localparam [1:0] DIR_N = 2'b00;
    localparam [1:0] DIR_S = 2'b01;
    localparam [1:0] DIR_E = 2'b10;
    localparam [1:0] DIR_W = 2'b11;

    // Counters
    integer check_count;
    integer pass_count;
    integer fail_count;

    // Device under test
    emergency_request_manager dut (
        .clk                 (clk),
        .reset               (reset),
        .emergency_valid     (emergency_valid),
        .emergency_direction (emergency_direction),
        .emergency_served    (emergency_served),
        .emergency_ready     (emergency_ready),
        .emergency_pending   (emergency_pending),
        .emergency_phase     (emergency_phase)
    );

    // Clock generator: 10 ns period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ------------------------------------------------------------------
    // Single-bit check with PASS/FAIL reporting
    // ------------------------------------------------------------------
    task check_bit;
        input        actual;
        input        expected;
        input [8*40-1:0] label;
        begin
            check_count = check_count + 1;
            if (actual === expected) begin
                pass_count = pass_count + 1;
                $display("PASS [%0t]: %0s = %b", $time, label, actual);
            end else begin
                fail_count = fail_count + 1;
                $display("FAIL [%0t]: %0s = %b (expected %b)",
                         $time, label, actual, expected);
            end
        end
    endtask

    // ------------------------------------------------------------------
    // One clock cycle with reset deasserted.
    //   - drive inputs on the falling edge
    //   - check emergency_ready before the rising edge
    //   - check registered outputs after the rising edge
    //   - chk_phase = 0 skips the phase check (phase is don't-care while
    //     pending is low)
    // ------------------------------------------------------------------
    task cycle;
        input        v;
        input [1:0]  d;
        input        s;
        input        exp_ready;
        input        exp_pending;
        input        exp_phase;
        input        chk_phase;
        input [8*32-1:0] name;
        begin
            @(negedge clk);
            reset               = 1'b0;
            emergency_valid     = v;
            emergency_direction = d;
            emergency_served    = s;

            #1; // let combinational logic settle
            check_bit(emergency_ready, exp_ready, {name, " ready"});

            @(posedge clk);
            #1; // let registers update
            check_bit(emergency_pending, exp_pending, {name, " pending"});
            if (chk_phase)
                check_bit(emergency_phase, exp_phase, {name, " phase"});
        end
    endtask

    // ------------------------------------------------------------------
    // One clock cycle with reset asserted
    // ------------------------------------------------------------------
    task do_reset;
        input [8*32-1:0] name;
        begin
            @(negedge clk);
            reset               = 1'b1;
            emergency_valid     = 1'b0;
            emergency_direction = 2'b00;
            emergency_served    = 1'b0;

            @(posedge clk);
            #1;
            check_bit(emergency_pending, 1'b0, {name, " pending"});
            check_bit(emergency_phase,   1'b0, {name, " phase"});
        end
    endtask

    // ------------------------------------------------------------------
    // Main test sequence
    // ------------------------------------------------------------------
    initial begin
        check_count         = 0;
        pass_count          = 0;
        fail_count          = 0;
        reset               = 1'b0;
        emergency_valid     = 1'b0;
        emergency_direction = 2'b00;
        emergency_served    = 1'b0;

        $display("==================================================");
        $display(" CrossFlow: tb_emergency_request_manager started");
        $display("==================================================");

        // ---- Test 1: reset behaviour ----
        $display("--- Test 1: Reset ---");
        do_reset("T1 reset");
        do_reset("T1 reset (2nd cycle)");

        // Idle after reset: ready high, nothing pending
        //     valid  dir    served ready pend  phase chkph name
        cycle(1'b0,  DIR_N, 1'b0,  1'b1, 1'b0, 1'b0, 1'b0, "T1 idle");

        // ---- Test 2: North request accepted ----
        $display("--- Test 2: North request ---");
        cycle(1'b1,  DIR_N, 1'b0,  1'b1, 1'b1, 1'b0, 1'b1, "T2 North accept");

        // ---- Test 3: request stays pending after valid goes low ----
        $display("--- Test 3: Request remains pending ---");
        // Direction input changes to West (phase 1) but valid is low:
        // pending and phase must not change; ready must be low (busy).
        cycle(1'b0,  DIR_W, 1'b0,  1'b0, 1'b1, 1'b0, 1'b1, "T3 hold 1");
        cycle(1'b0,  DIR_W, 1'b0,  1'b0, 1'b1, 1'b0, 1'b1, "T3 hold 2");

        // ---- Test 4: request clears when served ----
        $display("--- Test 4: Served clears request ---");
        cycle(1'b0,  DIR_N, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T4 served");
        cycle(1'b0,  DIR_N, 1'b0,  1'b1, 1'b0, 1'b0, 1'b0, "T4 idle");

        // ---- Test 5: South request accepted ----
        $display("--- Test 5: South request ---");
        cycle(1'b1,  DIR_S, 1'b0,  1'b1, 1'b1, 1'b0, 1'b1, "T5 South accept");
        cycle(1'b0,  DIR_S, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T5 served");

        // ---- Test 6: East request accepted ----
        $display("--- Test 6: East request ---");
        cycle(1'b1,  DIR_E, 1'b0,  1'b1, 1'b1, 1'b1, 1'b1, "T6 East accept");
        cycle(1'b0,  DIR_E, 1'b0,  1'b0, 1'b1, 1'b1, 1'b1, "T6 East hold");
        cycle(1'b0,  DIR_E, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T6 served");

        // ---- Test 7: West request accepted ----
        $display("--- Test 7: West request ---");
        cycle(1'b1,  DIR_W, 1'b0,  1'b1, 1'b1, 1'b1, 1'b1, "T7 West accept");

        // ---- Test 8: new request accepted in same cycle as served ----
        // West (phase 1) is pending; serve it while a North request arrives.
        $display("--- Test 8: Served + new request, same cycle ---");
        cycle(1'b1,  DIR_N, 1'b1,  1'b1, 1'b1, 1'b0, 1'b1, "T8 served+North");
        // Again: North pending, serve it while an East request arrives.
        cycle(1'b1,  DIR_E, 1'b1,  1'b1, 1'b1, 1'b1, 1'b1, "T8 served+East");
        // Again: East pending, serve it while a South request arrives.
        cycle(1'b1,  DIR_S, 1'b1,  1'b1, 1'b1, 1'b0, 1'b1, "T8 served+South");
        // Finally serve with no new request
        cycle(1'b0,  DIR_S, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T8 final served");

        // ---- Test 9: second request rejected while busy ----
        $display("--- Test 9: Second request rejected while busy ---");
        cycle(1'b1,  DIR_N, 1'b0,  1'b1, 1'b1, 1'b0, 1'b1, "T9 North accept");
        // West request offered while busy and not served: ready must be low
        // and the stored phase must stay 0 (North-South).
        cycle(1'b1,  DIR_W, 1'b0,  1'b0, 1'b1, 1'b0, 1'b1, "T9 West rejected 1");
        cycle(1'b1,  DIR_W, 1'b0,  1'b0, 1'b1, 1'b0, 1'b1, "T9 West rejected 2");
        // Now serve while West is still being held: West is accepted.
        cycle(1'b1,  DIR_W, 1'b1,  1'b1, 1'b1, 1'b1, 1'b1, "T9 West accepted");
        cycle(1'b0,  DIR_W, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T9 served");

        // ---- Test 10: all four direction-to-phase mappings (summary) ----
        $display("--- Test 10: Direction-to-phase mapping ---");
        cycle(1'b1,  DIR_N, 1'b0,  1'b1, 1'b1, 1'b0, 1'b1, "T10 N -> NS");
        cycle(1'b0,  DIR_N, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T10 clear");
        cycle(1'b1,  DIR_S, 1'b0,  1'b1, 1'b1, 1'b0, 1'b1, "T10 S -> NS");
        cycle(1'b0,  DIR_S, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T10 clear");
        cycle(1'b1,  DIR_E, 1'b0,  1'b1, 1'b1, 1'b1, 1'b1, "T10 E -> EW");
        cycle(1'b0,  DIR_E, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T10 clear");
        cycle(1'b1,  DIR_W, 1'b0,  1'b1, 1'b1, 1'b1, 1'b1, "T10 W -> EW");

        // ---- Test 11: reset clears a pending request ----
        // West (phase 1) is pending here, so the reset must clear both
        // pending and phase.
        $display("--- Test 11: Reset while pending ---");
        do_reset("T11 reset while pending");
        cycle(1'b0,  DIR_N, 1'b0,  1'b1, 1'b0, 1'b0, 1'b0, "T11 idle");

        // ---- Test 12: served with nothing pending ----
        $display("--- Test 12: Served while idle ---");
        cycle(1'b0,  DIR_N, 1'b1,  1'b1, 1'b0, 1'b0, 1'b0, "T12 served idle");

        // ---- Final summary ----
        $display("==================================================");
        $display(" TEST SUMMARY");
        $display("   Total checks : %0d", check_count);
        $display("   Passed       : %0d", pass_count);
        $display("   Failed       : %0d", fail_count);
        if (fail_count == 0)
            $display("   RESULT       : ALL TESTS PASSED");
        else
            $display("   RESULT       : SOME TESTS FAILED");
        $display("==================================================");

        $finish;
    end

endmodule