`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_phase_demand_calculator
// Description : Exhaustive self-checking testbench for phase_demand_calculator.
//               Applies all 4^4 = 256 combinations of the four 2-bit density
//               inputs, computes expected results independently, compares them
//               with the DUT outputs and prints PASS/FAIL plus a final summary.
//////////////////////////////////////////////////////////////////////////////////

module tb_phase_demand_calculator;

    // DUT inputs
    reg  [1:0] density_north;
    reg  [1:0] density_south;
    reg  [1:0] density_east;
    reg  [1:0] density_west;

    // DUT outputs
    wire [2:0] ns_demand;
    wire [2:0] ew_demand;

    // Expected values (computed independently of the DUT, using integers)
    integer exp_ns;
    integer exp_ew;

    // Loop variable covering all 256 input combinations
    integer i;

    // Counters
    integer test_count;
    integer pass_count;
    integer fail_count;

    // Device under test
    phase_demand_calculator dut (
        .density_north (density_north),
        .density_south (density_south),
        .density_east  (density_east),
        .density_west  (density_west),
        .ns_demand     (ns_demand),
        .ew_demand     (ew_demand)
    );

    initial begin
        test_count = 0;
        pass_count = 0;
        fail_count = 0;

        $display("==================================================");
        $display(" CrossFlow: tb_phase_demand_calculator started");
        $display("==================================================");

        for (i = 0; i < 256; i = i + 1) begin
            // Split loop index into the four 2-bit inputs
            density_north = i[7:6];
            density_south = i[5:4];
            density_east  = i[3:2];
            density_west  = i[1:0];

            // Allow combinational logic to settle
            #10;

            // Independent expected-value calculation (32-bit integer math)
            exp_ns = density_north + density_south;
            exp_ew = density_east  + density_west;

            test_count = test_count + 1;

            if ((ns_demand === exp_ns[2:0]) && (ew_demand === exp_ew[2:0])) begin
                pass_count = pass_count + 1;
                $display("PASS: N=%0d S=%0d E=%0d W=%0d | NS=%0d (exp %0d) EW=%0d (exp %0d)",
                         density_north, density_south, density_east, density_west,
                         ns_demand, exp_ns, ew_demand, exp_ew);
            end else begin
                fail_count = fail_count + 1;
                $display("FAIL: N=%0d S=%0d E=%0d W=%0d | NS=%0d (exp %0d) EW=%0d (exp %0d)",
                         density_north, density_south, density_east, density_west,
                         ns_demand, exp_ns, ew_demand, exp_ew);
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