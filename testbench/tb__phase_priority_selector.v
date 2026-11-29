`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_phase_priority_selector
// Description : Exhaustive self-checking testbench for phase_priority_selector.
//               Tests every valid ns_demand (0..6), every valid ew_demand (0..6)
//               and both last_served_phase values: 7 x 7 x 2 = 98 test cases.
//               Expected output is computed independently using integer
//               arithmetic and compared with the DUT using case equality (===).
//////////////////////////////////////////////////////////////////////////////////

module tb_phase_priority_selector;

    // DUT inputs
    reg  [2:0] ns_demand;
    reg  [2:0] ew_demand;
    reg        last_served_phase;

    // DUT output
    wire       selected_phase;

    // Loop variables
    integer ns_i;
    integer ew_i;
    integer last_i;

    // Expected output (computed independently of the DUT)
    reg        expected_phase;

    // Counters
    integer test_count;
    integer pass_count;
    integer fail_count;

    // Device under test
    phase_priority_selector dut (
        .ns_demand         (ns_demand),
        .ew_demand         (ew_demand),
        .last_served_phase (last_served_phase),
        .selected_phase    (selected_phase)
    );

    initial begin
        test_count = 0;
        pass_count = 0;
        fail_count = 0;

        $display("==================================================");
        $display(" CrossFlow: tb_phase_priority_selector started");
        $display("==================================================");

        for (ns_i = 0; ns_i <= 6; ns_i = ns_i + 1) begin
            for (ew_i = 0; ew_i <= 6; ew_i = ew_i + 1) begin
                for (last_i = 0; last_i <= 1; last_i = last_i + 1) begin

                    // Apply stimulus
                    ns_demand         = ns_i;
                    ew_demand         = ew_i;
                    last_served_phase = last_i;

                    // Allow combinational logic to settle
                    #10;

                    // Independent expected-value calculation using the
                    // loop integers (not the DUT's 3-bit signals)
                    if (ns_i > ew_i)
                        expected_phase = 1'b0;               // Rule 1
                    else if (ew_i > ns_i)
                        expected_phase = 1'b1;               // Rule 2
                    else if (last_i == 0)
                        expected_phase = 1'b1;               // Rule 3
                    else
                        expected_phase = 1'b0;               // Rule 4

                    test_count = test_count + 1;

                    // Case equality also catches X/Z on the output
                    if (selected_phase === expected_phase) begin
                        pass_count = pass_count + 1;
                        $display("PASS: NS=%0d EW=%0d LAST=%0d | SEL=%0d (exp %0d)",
                                 ns_i, ew_i, last_i, selected_phase, expected_phase);
                    end else begin
                        fail_count = fail_count + 1;
                        $display("FAIL: NS=%0d EW=%0d LAST=%0d | SEL=%b (exp %0d)",
                                 ns_i, ew_i, last_i, selected_phase, expected_phase);
                    end

                end
            end
        end

        $display("==================================================");
        $display(" TEST SUMMARY");
        $display("   Total tests : %0d", test_count);
        $display("   Passed      : %0d", pass_count);
        $display("   Failed      : %0d", fail_count);
        if (fail_count == 0)
            $display("   RESULT      : ALL TESTS PASSED");
        else
            $display("   RESULT      : SOME TESTS FAILED");
        $display("==================================================");

        $finish;
    end

endmodule