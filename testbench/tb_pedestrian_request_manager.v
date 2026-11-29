`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_pedestrian_request_manager
// Description : Self-checking testbench for pedestrian_request_manager.
//
//               Timing (10 ns clock):
//                 - Inputs are driven on the falling clock edge.
//                 - pedestrian_pending is checked 1 ns after the rising edge.
//               Every comparison uses === and counts as one test.
//////////////////////////////////////////////////////////////////////////////////

module tb_pedestrian_request_manager;

    // DUT inputs
    reg  clk;
    reg  reset;
    reg  pedestrian_request;
    reg  request_served;

    // DUT output
    wire pedestrian_pending;

    // Counters
    integer total_tests;
    integer passed_tests;
    integer failed_tests;

    // Device under test
    pedestrian_request_manager dut (
        .clk                (clk),
        .reset              (reset),
        .pedestrian_request (pedestrian_request),
        .request_served     (request_served),
        .pedestrian_pending (pedestrian_pending)
    );

    // Clock generator: 10 ns period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ------------------------------------------------------------------
    // One clock cycle: drive inputs on the falling edge, then check the
    // registered output just after the following rising edge.
    // ------------------------------------------------------------------
    task step;
        input            rst;
        input            req;
        input            srv;
        input            exp_pending;
        input [8*40-1:0] name;
        begin
            @(negedge clk);
            reset              = rst;
            pedestrian_request = req;
            request_served     = srv;

            @(posedge clk);
            #1;

            total_tests = total_tests + 1;
            if (pedestrian_pending === exp_pending) begin
                passed_tests = passed_tests + 1;
                $display("PASS [%0t]: %0s | pending = %b", $time, name, pedestrian_pending);
            end else begin
                failed_tests = failed_tests + 1;
                $display("FAIL [%0t]: %0s | pending = %b (expected %b)",
                         $time, name, pedestrian_pending, exp_pending);
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Main test sequence
    //   step(rst, req, srv, expected_pending, name)
    // ------------------------------------------------------------------
    initial begin
        total_tests        = 0;
        passed_tests       = 0;
        failed_tests       = 0;
        reset              = 1'b0;
        pedestrian_request = 1'b0;
        request_served     = 1'b0;

        $display("==================================================");
        $display(" CrossFlow: tb_pedestrian_request_manager started");
        $display("==================================================");

        // ---- Test 1: reset clears the pending request ----
        $display("--- Test 1: Reset ---");
        step(1'b1, 1'b0, 1'b0, 1'b0, "T1 reset");
        step(1'b1, 1'b0, 1'b0, 1'b0, "T1 reset (2nd cycle)");

        // ---- Test 2: no request keeps output LOW ----
        $display("--- Test 2: No request ---");
        step(1'b0, 1'b0, 1'b0, 1'b0, "T2 idle 1");
        step(1'b0, 1'b0, 1'b0, 1'b0, "T2 idle 2");
        step(1'b0, 1'b0, 1'b0, 1'b0, "T2 idle 3");

        // ---- Test 3: short request pulse sets output HIGH ----
        $display("--- Test 3: Request pulse ---");
        step(1'b0, 1'b1, 1'b0, 1'b1, "T3 request pulse");

        // ---- Test 4: output stays HIGH after pulse disappears ----
        $display("--- Test 4: Request remains pending ---");
        step(1'b0, 1'b0, 1'b0, 1'b1, "T4 hold 1");
        step(1'b0, 1'b0, 1'b0, 1'b1, "T4 hold 2");
        step(1'b0, 1'b0, 1'b0, 1'b1, "T4 hold 3");

        // ---- Test 5: service confirmation clears the request ----
        $display("--- Test 5: Service clears request ---");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T5 served");
        step(1'b0, 1'b0, 1'b0, 1'b0, "T5 stays cleared");

        // ---- Test 6: simultaneous request and service ----
        $display("--- Test 6: Request + served in same cycle ---");
        // Pending request being served while a new request arrives
        step(1'b0, 1'b1, 1'b0, 1'b1, "T6 setup request");
        step(1'b0, 1'b1, 1'b1, 1'b1, "T6 request+served (pending)");
        step(1'b0, 1'b0, 1'b0, 1'b1, "T6 still pending");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T6 final served");
        // Request and served together while idle
        step(1'b0, 1'b1, 1'b1, 1'b1, "T6 request+served (idle)");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T6 cleanup served");

        // ---- Test 7: multiple requests ----
        $display("--- Test 7: Multiple requests ---");
        step(1'b0, 1'b1, 1'b0, 1'b1, "T7 request A");
        step(1'b0, 1'b1, 1'b0, 1'b1, "T7 request B while pending");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T7 served A/B");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T7 served while idle");
        step(1'b0, 1'b1, 1'b0, 1'b1, "T7 request C");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T7 served C");
        step(1'b0, 1'b1, 1'b0, 1'b1, "T7 request D");
        step(1'b0, 1'b0, 1'b0, 1'b1, "T7 D hold");
        step(1'b0, 1'b0, 1'b1, 1'b0, "T7 served D");

        // ---- Test 8: reset clears an already pending request ----
        $display("--- Test 8: Reset while pending ---");
        step(1'b0, 1'b1, 1'b0, 1'b1, "T8 request");
        step(1'b0, 1'b0, 1'b0, 1'b1, "T8 pending");
        step(1'b1, 1'b0, 1'b0, 1'b0, "T8 reset clears pending");
        step(1'b0, 1'b0, 1'b0, 1'b0, "T8 stays cleared");
        // Reset takes priority over a simultaneous request
        step(1'b1, 1'b1, 1'b0, 1'b0, "T8 reset beats request");
        step(1'b0, 1'b0, 1'b0, 1'b0, "T8 idle after reset");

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