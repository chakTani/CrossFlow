`timescale 1ns / 1ps
//==============================================================================
// Testbench : tb_green_time_calculator   (Verilog-2001, Vivado 2018.2 xsim)
// Stimulus is driven on the falling clock edge; the DUT samples on the rising
// edge, so there are no races. Every task returns on a falling clock edge.
//==============================================================================
module tb_green_time_calculator;

    reg        clk;
    reg        reset;
    reg  [2:0] phase_demand;
    reg        calculate;

    wire [5:0] green_duration;
    wire       duration_valid;

    integer pass_count;
    integer fail_count;
    integer exp_pulses;      // duration_valid pulses the TB expects so far
    integer pulse_count;     // duration_valid pulses observed
    reg     wide_pulse_err;  // duration_valid high for >1 consecutive clock
    reg     dv_prev;

    green_time_calculator dut (
        .clk           (clk),
        .reset         (reset),
        .phase_demand  (phase_demand),
        .calculate     (calculate),
        .green_duration(green_duration),
        .duration_valid(duration_valid)
    );

    // 100 MHz clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // duration_valid pulse monitor
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        dv_prev <= duration_valid;
        if (duration_valid === 1'b1 && dv_prev !== 1'b1)
            pulse_count = pulse_count + 1;
        if (duration_valid === 1'b1 && dv_prev === 1'b1)
            wide_pulse_err = 1'b1;
    end

    //--------------------------------------------------------------------------
    // Independent reference: hard-coded table from the specification
    //--------------------------------------------------------------------------
    function [5:0] expected_green;
        input [2:0] p;
        begin
            case (p)
                3'd0:    expected_green = 6'd10;
                3'd1:    expected_green = 6'd13;
                3'd2:    expected_green = 6'd16;
                3'd3:    expected_green = 6'd19;
                3'd4:    expected_green = 6'd22;
                3'd5:    expected_green = 6'd25;
                default: expected_green = 6'd28;   // 6, and clamped 7
            endcase
        end
    endfunction

    //--------------------------------------------------------------------------
    // Helper tasks
    //--------------------------------------------------------------------------
    task check;
        input          cond;
        input [8*56:1] name;
        begin
            if (cond) begin
                pass_count = pass_count + 1;
                $display("[PASS] %0s", name);
            end else begin
                fail_count = fail_count + 1;
                $display("[FAIL] %0s  (time %0t)", name, $time);
            end
        end
    endtask

    task idle;
        input integer n;
        begin
            repeat (n) @(negedge clk);
        end
    endtask

    task apply_reset;
        begin
            reset = 1'b1;
            @(negedge clk);
            @(negedge clk);
            reset = 1'b0;
        end
    endtask

    // One-cycle calculate pulse. Returns on the falling edge right after the
    // DUT captured it, i.e. when duration_valid and the new duration are
    // visible.
    task pulse_calculate;
        input [2:0] p;
        begin
            phase_demand = p;
            calculate    = 1'b1;
            @(negedge clk);
            calculate    = 1'b0;
            exp_pulses   = exp_pulses + 1;
        end
    endtask

    integer k;

    //--------------------------------------------------------------------------
    // Main test sequence
    //--------------------------------------------------------------------------
    initial begin
        pass_count     = 0;
        fail_count     = 0;
        exp_pulses     = 0;
        pulse_count    = 0;
        wide_pulse_err = 1'b0;
        dv_prev        = 1'b0;
        reset          = 1'b0;
        phase_demand   = 3'd0;
        calculate      = 1'b0;

        @(negedge clk);
        apply_reset;
        idle(2);

        $display("\n=== T1: reset behaviour ===");
        check(green_duration === 6'd0, "T1 green_duration cleared by reset");
        check(duration_valid === 1'b0, "T1 duration_valid cleared by reset");

        $display("\n=== T2: every valid demand value 0..6 ===");
        for (k = 0; k <= 6; k = k + 1) begin
            pulse_calculate(k[2:0]);
            check(duration_valid === 1'b1, "T2 duration_valid asserted");
            check(green_duration === expected_green(k[2:0]),
                  "T2 green_duration matches table for demand");
            $display("       P=%0d -> G=%0d s (expected %0d s)",
                     k, green_duration, expected_green(k[2:0]));
            @(negedge clk);
            check(duration_valid === 1'b0, "T2 duration_valid lasts one clock");
            idle(1);
        end
        check(pulse_count == exp_pulses, "T2 one valid pulse per calculation");

        $display("\n=== T3: demand > 6 clamped to 6 ===");
        pulse_calculate(3'd0);              // start from a known different value
        idle(1);
        pulse_calculate(3'd7);
        check(duration_valid === 1'b1, "T3 duration_valid asserted for demand 7");
        check(green_duration === 6'd28, "T3 demand 7 clamped, G = 28 s");
        @(negedge clk);
        check(duration_valid === 1'b0, "T3 duration_valid lasts one clock");
        idle(1);
        check(pulse_count == exp_pulses, "T3 pulse count correct");

        $display("\n=== T4: duration retained while calculate is LOW ===");
        pulse_calculate(3'd3);              // G = 19
        idle(1);
        check(green_duration === 6'd19, "T4 setup: G = 19 s");
        phase_demand = 3'd6;                // change input, no calculate
        idle(5);
        check(green_duration === 6'd19, "T4 duration unchanged, demand changed");
        phase_demand = 3'd0;
        idle(5);
        check(green_duration === 6'd19, "T4 duration unchanged after more changes");
        check(duration_valid === 1'b0, "T4 duration_valid stays low");
        check(pulse_count == exp_pulses, "T4 no spurious valid pulses");

        $display("\n=== T5: new calculation replaces previous duration ===");
        pulse_calculate(3'd6);
        check(green_duration === 6'd28, "T5 first result G = 28 s");
        idle(2);
        pulse_calculate(3'd0);
        check(green_duration === 6'd10, "T5 replaced by G = 10 s");
        idle(2);
        pulse_calculate(3'd5);
        check(green_duration === 6'd25, "T5 replaced by G = 25 s");
        idle(2);
        pulse_calculate(3'd2);
        check(green_duration === 6'd16, "T5 replaced by G = 16 s");
        idle(2);
        check(pulse_count == exp_pulses, "T5 pulse count correct");

        check(wide_pulse_err === 1'b0,
              "T5 duration_valid never wider than 1 clock so far");

        $display("\n=== T6: back-to-back calculate pulses ===");
        // Calculate sampled high in consecutive clocks: new value each clock
        phase_demand = 3'd1;
        calculate    = 1'b1;
        @(negedge clk);
        check(green_duration === 6'd13, "T6 back-to-back first result G = 13 s");
        phase_demand = 3'd4;
        @(negedge clk);
        calculate    = 1'b0;
        check(green_duration === 6'd22, "T6 back-to-back second result G = 22 s");
        check(duration_valid === 1'b1, "T6 duration_valid high on second result");
        @(negedge clk);
        check(duration_valid === 1'b0, "T6 duration_valid low after last pulse");
        idle(2);
        // two calculate clocks -> two valid clocks (valid is high for both, so
        // the rising-edge monitor sees one long pulse; not counted as an error
        // here and not included in pulse accounting)
        wide_pulse_err = 1'b0;
        exp_pulses     = pulse_count;       // resync after intentional burst

        $display("\n=== T7: reset clears a stored duration ===");
        pulse_calculate(3'd4);
        check(green_duration === 6'd22, "T7 setup: G = 22 s");
        apply_reset;
        check(green_duration === 6'd0, "T7 reset clears green_duration");
        check(duration_valid === 1'b0, "T7 reset clears duration_valid");
        idle(2);
        pulse_calculate(3'd1);
        check(green_duration === 6'd13, "T7 normal operation after reset");
        idle(2);
        check(pulse_count == exp_pulses, "T7 pulse count correct");

        $display("\n=== T8: reset during calculate ===");
        phase_demand = 3'd6;
        calculate    = 1'b1;
        reset        = 1'b1;
        @(negedge clk);
        calculate    = 1'b0;
        reset        = 1'b0;
        check(green_duration === 6'd0, "T8 reset has priority over calculate");
        check(duration_valid === 1'b0, "T8 no valid pulse when reset wins");
        idle(2);

        $display("\n=== Global check ===");
        check(wide_pulse_err === 1'b0,
              "G1 duration_valid never wider than 1 clock per pulse");

        //----------------------------------------------------------------------
        $display("\n==============================================");
        $display(" TEST SUMMARY : %0d passed, %0d failed (total %0d)",
                 pass_count, fail_count, pass_count + fail_count);
        if (fail_count == 0)
            $display(" RESULT       : ALL TESTS PASSED");
        else
            $display(" RESULT       : SOME TESTS FAILED");
        $display("==============================================\n");
        $finish;
    end

    // Watchdog
    initial begin
        #100000;
        $display("[FAIL] Watchdog timeout");
        $finish;
    end

endmodule