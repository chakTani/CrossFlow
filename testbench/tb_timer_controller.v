`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_timer_controller
// Description : Self-checking testbench for timer_controller with
//               CLK_FREQ_HZ = 4 (one "second" = 4 clock cycles).
//
//               Timing (10 ns clock):
//                 - Inputs are driven on the falling clock edge.
//                 - Outputs are checked 1 ns after the rising edge.
//               Every comparison uses === and counts as one test.
//
//               For a start at edge 0 with duration D and CLK_FREQ_HZ = 4:
//                 edges 1 .. (4*D - 1) : active = 1, expired = 0
//                 edge  4*D            : active = 0, expired = 1 (one cycle)
//////////////////////////////////////////////////////////////////////////////////

module tb_timer_controller;

    localparam integer TB_CLK_FREQ = 4;

    // DUT inputs
    reg        clk;
    reg        reset;
    reg        start_timer;
    reg  [5:0] duration_seconds;

    // DUT outputs
    wire       timer_expired;
    wire       timer_active;

    // Counters
    integer total_tests;
    integer passed_tests;
    integer failed_tests;

    // Device under test
    timer_controller #(.CLK_FREQ_HZ(TB_CLK_FREQ)) dut (
        .clk              (clk),
        .reset            (reset),
        .start_timer      (start_timer),
        .duration_seconds (duration_seconds),
        .timer_expired    (timer_expired),
        .timer_active     (timer_active)
    );

    // Clock generator: 10 ns period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ------------------------------------------------------------------
    // One clock cycle: drive inputs on the falling edge, check both
    // outputs 1 ns after the next rising edge.
    // ------------------------------------------------------------------
    task step;
        input            rst;
        input            start;
        input [5:0]      dur;
        input            exp_active;
        input            exp_expired;
        input [8*40-1:0] name;
        begin
            @(negedge clk);
            reset            = rst;
            start_timer      = start;
            duration_seconds = dur;

            @(posedge clk);
            #1;

            total_tests = total_tests + 1;
            if ((timer_active === exp_active) && (timer_expired === exp_expired)) begin
                passed_tests = passed_tests + 1;
                $display("PASS [%0t]: %0s | active=%b expired=%b",
                         $time, name, timer_active, timer_expired);
            end else begin
                failed_tests = failed_tests + 1;
                $display("FAIL [%0t]: %0s | active=%b expired=%b (expected %b %b)",
                         $time, name, timer_active, timer_expired,
                         exp_active, exp_expired);
            end
        end
    endtask

    // Run n idle cycles (no reset, no start) with the same expected outputs
    task run_check;
        input integer    n;
        input            exp_active;
        input            exp_expired;
        input [8*40-1:0] name;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1)
                step(1'b0, 1'b0, 6'd0, exp_active, exp_expired, name);
        end
    endtask

    // ------------------------------------------------------------------
    // Main test sequence
    // ------------------------------------------------------------------
    initial begin
        total_tests      = 0;
        passed_tests     = 0;
        failed_tests     = 0;
        reset            = 1'b0;
        start_timer      = 1'b0;
        duration_seconds = 6'd0;

        $display("==================================================");
        $display(" CrossFlow: tb_timer_controller started");
        $display(" CLK_FREQ_HZ = %0d (1 second = %0d clock cycles)",
                 TB_CLK_FREQ, TB_CLK_FREQ);
        $display("==================================================");

        // ---- Test 1: reset clears the timer ----
        $display("--- Test 1: Reset ---");
        step(1'b1, 1'b0, 6'd0, 1'b0, 1'b0, "T1 reset");
        step(1'b1, 1'b0, 6'd0, 1'b0, 1'b0, "T1 reset (2nd cycle)");

        // ---- Test 2: inactive without a start pulse ----
        $display("--- Test 2: No start pulse ---");
        run_check(6, 1'b0, 1'b0, "T2 idle");

        // ---- Tests 3-7: 3-second timer ----
        $display("--- Test 3: Start 3 s timer ---");
        step(1'b0, 1'b1, 6'd3, 1'b1, 1'b0, "T3 start 3s");

        $display("--- Test 4: No early expiry (11 cycles) ---");
        run_check(11, 1'b1, 1'b0, "T4 counting");

        $display("--- Test 5: Expiry after 12 cycles (3 ticks) ---");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b1, "T5 expired pulse");

        $display("--- Test 6: expired is exactly one cycle ---");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b0, "T6 pulse gone");

        $display("--- Test 7: Inactive after expiry, no restart ---");
        run_check(16, 1'b0, 1'b0, "T7 stays inactive");

        // ---- Test 8: restart with new duration ----
        // Start 5 s, restart with 2 s after 7 edges: expiry must come
        // 8 cycles after the restart, not after the original 5 s.
        $display("--- Test 8: Restart with new duration ---");
        step(1'b0, 1'b1, 6'd5, 1'b1, 1'b0, "T8 start 5s");
        run_check(6, 1'b1, 1'b0, "T8 counting (past 1st tick)");
        step(1'b0, 1'b1, 6'd2, 1'b1, 1'b0, "T8 restart 2s");
        run_check(7, 1'b1, 1'b0, "T8 new countdown");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b1, "T8 expires after new 2s");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b0, "T8 pulse gone");

        // ---- Test 9: restart resets the one-second divider ----
        // Restart mid-second (divider = 2). With a divider reset, a 1 s
        // timer expires 4 cycles later. Without it, expiry would come
        // early, so this check would fail.
        $display("--- Test 9: Restart resets divider ---");
        step(1'b0, 1'b1, 6'd5, 1'b1, 1'b0, "T9 start 5s");
        run_check(2, 1'b1, 1'b0, "T9 counting");
        step(1'b0, 1'b1, 6'd1, 1'b1, 1'b0, "T9 restart 1s mid-second");
        run_check(3, 1'b1, 1'b0, "T9 full second needed");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b1, "T9 expires after 4 cycles");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b0, "T9 pulse gone");

        // ---- Test 10: start coincident with an expiry event ----
        // The timer would expire on the next edge, but a new start arrives
        // on that same edge. The start wins: no expired pulse, new countdown.
        $display("--- Test 10: Start coincident with expiry ---");
        step(1'b0, 1'b1, 6'd1, 1'b1, 1'b0, "T10 start 1s");
        run_check(3, 1'b1, 1'b0, "T10 counting");
        step(1'b0, 1'b1, 6'd2, 1'b1, 1'b0, "T10 start on expiry edge");
        run_check(7, 1'b1, 1'b0, "T10 new countdown");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b1, "T10 expires after new 2s");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b0, "T10 pulse gone");

        // ---- Extra A: start coincident with a one-second tick ----
        $display("--- Extra A: Start coincident with tick ---");
        step(1'b0, 1'b1, 6'd5, 1'b1, 1'b0, "XA start 5s");
        run_check(3, 1'b1, 1'b0, "XA counting");
        step(1'b0, 1'b1, 6'd2, 1'b1, 1'b0, "XA start on tick edge");
        run_check(7, 1'b1, 1'b0, "XA new countdown");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b1, "XA expires after 2s");
        step(1'b0, 1'b0, 6'd0, 1'b0, 1'b0, "XA pulse gone");

        // ---- Extra B: reset while running ----
        $display("--- Extra B: Reset while running ---");
        step(1'b0, 1'b1, 6'd3, 1'b1, 1'b0, "XB start 3s");
        run_check(2, 1'b1, 1'b0, "XB counting");
        step(1'b1, 1'b0, 6'd0, 1'b0, 1'b0, "XB reset clears timer");
        run_check(14, 1'b0, 1'b0, "XB stays idle");

        // ---- Final summary ----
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