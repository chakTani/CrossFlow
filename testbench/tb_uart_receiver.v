`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench   : tb_uart_receiver
// Description : Self-checking testbench for uart_receiver.
//               CLK_FREQ_HZ = 160000, BAUD_RATE = 10000 -> CLKS_PER_BIT = 16.
//               (The 10 ns testbench clock is only a simulation convenience;
//                the ratio of clock to baud is what matters.)
//
//               Serial frames are generated bit by bit on rx (start bit,
//               8 data bits LSB first, stop bit); DUT outputs are never forced.
//               rx changes 1 ns after a rising clock edge.
//
//               A monitor samples every rising edge and checks:
//                 - data_valid is never HIGH for more than one clock cycle
//                 - data_out only changes on a cycle with data_valid
//////////////////////////////////////////////////////////////////////////////////

module tb_uart_receiver;

    localparam integer TB_CLK_FREQ_HZ = 160000;
    localparam integer TB_BAUD_RATE   = 10000;
    localparam integer CLKS           = TB_CLK_FREQ_HZ / TB_BAUD_RATE;  // 16

    reg        clk;
    reg        reset;
    reg        rx;
    wire [7:0] data_out;
    wire       data_valid;

    integer total_tests, passed_tests, failed_tests;

    uart_receiver #(
        .CLK_FREQ_HZ (TB_CLK_FREQ_HZ),
        .BAUD_RATE   (TB_BAUD_RATE)
    ) dut (
        .clk        (clk),
        .reset      (reset),
        .rx         (rx),
        .data_out   (data_out),
        .data_valid (data_valid)
    );

    // Clock: 10 ns period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Watchdog
    initial begin
        #500000;
        $display("FAIL: watchdog timeout");
        $finish;
    end

    // ------------------------------------------------------------------
    // Monitor
    // ------------------------------------------------------------------
    integer    valid_count;     // number of data_valid pulses (rising edges)
    integer    viol_wide;       // data_valid HIGH for more than one cycle
    integer    viol_change;     // data_out changed without data_valid
    reg        prev_valid;
    reg  [7:0] prev_data;
    reg  [7:0] last_data;       // data_out captured at the last valid pulse
    reg        mon_init;

    always @(posedge clk) begin
        if (reset) begin
            prev_valid = 1'b0;
            mon_init   = 1'b0;
        end
        else begin
            if (data_valid === 1'b1) begin
                if (!prev_valid) begin
                    valid_count = valid_count + 1;
                    last_data   = data_out;
                end
                else begin
                    viol_wide = viol_wide + 1;
                end
            end
            if (mon_init && (data_out !== prev_data) && (data_valid !== 1'b1))
                viol_change = viol_change + 1;
            prev_data  = data_out;
            prev_valid = (data_valid === 1'b1);
            mon_init   = 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // Check task
    // ------------------------------------------------------------------
    task check;
        input            cond;
        input [8*40-1:0] name;
        begin
            total_tests = total_tests + 1;
            if (cond) begin
                passed_tests = passed_tests + 1;
                $display("PASS [%0t]: %0s", $time, name);
            end else begin
                failed_tests = failed_tests + 1;
                $display("FAIL [%0t]: %0s | data_out=%h last_data=%h valid_count=%0d",
                         $time, name, data_out, last_data, valid_count);
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Serial stimulus tasks (all rx changes occur 1 ns after a rising edge)
    // ------------------------------------------------------------------
    task idle;
        input integer n;               // idle for n clock cycles
        begin
            rx = 1'b1;
            repeat (n) @(posedge clk);
            #1;
        end
    endtask

    task send_bit;                     // one bit period
        input b;
        begin
            rx = b;
            repeat (CLKS) @(posedge clk);
            #1;
        end
    endtask

    task send_frame;                   // start, 8 data bits LSB first, stop
        input [7:0] data;
        input       stop_bit;
        integer i;
        begin
            send_bit(1'b0);            // start bit
            for (i = 0; i < 8; i = i + 1)
                send_bit(data[i]);     // LSB first
            send_bit(stop_bit);        // stop bit
        end
    endtask

    // Send a good frame and check the pulse count and received data
    task send_expect;
        input [7:0]      data;
        input [8*24-1:0] name;
        integer before;
        begin
            before = valid_count;
            send_frame(data, 1'b1);
            check(valid_count == before + 1,              {name, " valid pulse"});
            check((last_data === data) && (data_out === data), {name, " data"});
        end
    endtask

    // ------------------------------------------------------------------
    // Main test sequence
    // ------------------------------------------------------------------
    integer before_cnt;
    reg [7:0] held_data;

    initial begin
        total_tests = 0; passed_tests = 0; failed_tests = 0;
        valid_count = 0; viol_wide = 0; viol_change = 0;
        last_data = 8'h00;
        reset = 1'b1;
        rx    = 1'b1;

        $display("==================================================");
        $display(" CrossFlow: tb_uart_receiver started");
        $display(" CLKS_PER_BIT = %0d", CLKS);
        $display("==================================================");

        repeat (4) @(posedge clk);
        #1;
        reset = 1'b0;

        // ---- T1: idle line ----
        $display("--- T1: Idle RX line ---");
        idle(CLKS * 30);
        check(valid_count == 0,       "T1 idle: no data_valid pulse");
        check(data_valid === 1'b0,    "T1 idle: data_valid low");
        check(data_out === 8'h00,     "T1 idle: data_out at reset value");

        // ---- T2-T5: required bytes ----
        $display("--- T2: 0x55 ---");
        send_expect(8'h55, "T2 0x55");
        idle(CLKS * 3);

        $display("--- T3: 0xA3 ---");
        send_expect(8'hA3, "T3 0xA3");
        idle(CLKS * 3);

        $display("--- T4: 0x00 ---");
        send_expect(8'h00, "T4 0x00");
        idle(CLKS * 3);

        $display("--- T5: 0xFF ---");
        send_expect(8'hFF, "T5 0xFF");
        idle(CLKS * 3);

        // ---- T6: LSB-first ordering (asymmetric patterns) ----
        $display("--- T6: LSB-first bit ordering ---");
        send_expect(8'h01, "T6 0x01 (not 0x80)");
        idle(CLKS * 3);
        send_expect(8'h80, "T6 0x80 (not 0x01)");

        // ---- T8: data_out holds between frames ----
        // (T7, single-cycle data_valid, is checked per frame above by the
        //  pulse count and at the end by the monitor.)
        $display("--- T8: data_out unchanged between frames ---");
        held_data  = data_out;
        before_cnt = valid_count;
        idle(CLKS * 6);
        check(data_out === held_data,        "T8 data_out unchanged while idle");
        check(valid_count == before_cnt,     "T8 no new data_valid while idle");
        check(data_valid === 1'b0,           "T8 data_valid low while idle");

        // ---- T9: invalid (LOW) stop bit rejected ----
        $display("--- T9: Framing error ---");
        held_data  = data_out;
        before_cnt = valid_count;
        send_frame(8'h3C, 1'b0);             // stop bit LOW
        idle(CLKS * 3);
        check(valid_count == before_cnt,     "T9 bad stop bit: no data_valid");
        check(data_out === held_data,        "T9 bad stop bit: data_out unchanged");

        // ---- T10: valid frame after framing error ----
        $display("--- T10: Valid frame after framing error ---");
        idle(CLKS);
        send_expect(8'hC9, "T10 0xC9 after error");
        idle(CLKS * 3);

        // ---- Extra A: back-to-back frames, no idle gap ----
        $display("--- Extra A: Back-to-back frames ---");
        before_cnt = valid_count;
        send_frame(8'h3C, 1'b1);
        check((valid_count == before_cnt + 1) && (last_data === 8'h3C),
                                             "XA first back-to-back frame");
        send_frame(8'hA5, 1'b1);
        check((valid_count == before_cnt + 2) && (last_data === 8'hA5) &&
              (data_out === 8'hA5),          "XA second back-to-back frame");
        idle(CLKS * 3);

        // ---- Extra B: short glitch on rx is not a start bit ----
        $display("--- Extra B: Start-bit glitch rejected ---");
        held_data  = data_out;
        before_cnt = valid_count;
        rx = 1'b0;
        repeat (3) @(posedge clk);           // LOW for only 3 clocks
        #1;
        idle(CLKS * 15);
        check(valid_count == before_cnt,     "XB glitch: no data_valid");
        check(data_out === held_data,        "XB glitch: data_out unchanged");
        send_expect(8'h96, "XB 0x96 after glitch");
        idle(CLKS * 3);

        // ---- Monitor results ----
        $display("--- Monitor results ---");
        check(viol_wide == 0,   "data_valid was always one clock cycle");
        check(viol_change == 0, "data_out changed only with data_valid");
        check(valid_count == 10, "Exactly 10 valid bytes were received");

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