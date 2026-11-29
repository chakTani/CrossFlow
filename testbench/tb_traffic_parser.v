`timescale 1ns / 1ps
//==============================================================================
// Testbench : tb_traffic_parser   (Verilog-2001, Vivado 2018.2 xsim)
// Stimulus is driven on the falling clock edge, DUT samples on the rising
// edge, so there are no races. Every task returns on a falling edge.
//==============================================================================
module tb_traffic_parser;

    reg        clk;
    reg        reset;
    reg  [7:0] data_in;
    reg        data_valid;
    reg        emergency_ready;

    wire [1:0] north_density, south_density, east_density, west_density;
    wire       density_update;
    wire       emergency_valid;
    wire [1:0] emergency_direction;
    wire       emergency_overflow;

    integer pass_count;
    integer fail_count;
    integer exp_updates;     // density_update pulses the TB expects so far
    integer update_count;    // density_update pulses observed
    reg     wide_pulse_err;  // density_update high for >1 consecutive clock
    reg     du_prev;

    traffic_parser dut (
        .clk                (clk),
        .reset              (reset),
        .data_in            (data_in),
        .data_valid         (data_valid),
        .emergency_ready    (emergency_ready),
        .north_density      (north_density),
        .south_density      (south_density),
        .east_density       (east_density),
        .west_density       (west_density),
        .density_update     (density_update),
        .emergency_valid    (emergency_valid),
        .emergency_direction(emergency_direction),
        .emergency_overflow (emergency_overflow)
    );

    // 100 MHz clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // density_update pulse monitor
    //--------------------------------------------------------------------------
    always @(posedge clk) begin
        du_prev <= density_update;
        if (density_update === 1'b1 && du_prev !== 1'b1)
            update_count = update_count + 1;
        if (density_update === 1'b1 && du_prev === 1'b1)
            wide_pulse_err = 1'b1;
    end

    //--------------------------------------------------------------------------
    // Helper tasks
    //--------------------------------------------------------------------------
    task check;
        input        cond;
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

    task check_dens;
        input [1:0] n, s, e, w;
        input [8*56:1] name;
        begin
            check((north_density === n) && (south_density === s) &&
                  (east_density  === e) && (west_density  === w), name);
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

    // One data_valid pulse (1 clk) followed by 'gap' idle clocks
    task send_byte;
        input [7:0]   b;
        input integer gap;
        begin
            data_in    = b;
            data_valid = 1'b1;
            @(negedge clk);          // DUT captured byte at the rising edge
            data_valid = 1'b0;
            data_in    = 8'h00;
            repeat (gap) @(negedge clk);
        end
    endtask

    // Sends 4 bytes. Returns on the falling edge right after byte 4 was
    // captured, i.e. when density_update (if any) is visible for one clock.
    task send_packet;
        input [7:0]   h, d, e, c;
        input integer gap;
        begin
            send_byte(h, gap);
            send_byte(d, gap);
            send_byte(e, gap);
            send_byte(c, 0);
        end
    endtask

    task check_updates;
        input [8*56:1] name;
        begin
            check(update_count == exp_updates, name);
        end
    endtask

    // Valid packet carrying an emergency in direction 'dir'
    // density 8'h5A -> N=1 S=1 E=2 W=2
    task send_emergency_packet;
        input [1:0] dir;
        reg   [7:0] em;
        begin
            em = {1'b1, dir, 5'b00000};
            send_packet(8'hA5, 8'h5A, em, (8'h5A ^ em), 1);
            exp_updates = exp_updates + 1;
        end
    endtask

    task ready_pulse;
        begin
            emergency_ready = 1'b1;
            @(negedge clk);
            emergency_ready = 1'b0;
        end
    endtask

    integer k;

    //--------------------------------------------------------------------------
    // Main test sequence
    //--------------------------------------------------------------------------
    initial begin
        pass_count     = 0;
        fail_count     = 0;
        exp_updates    = 0;
        update_count   = 0;
        wide_pulse_err = 1'b0;
        du_prev        = 1'b0;
        reset          = 1'b0;
        data_in        = 8'h00;
        data_valid     = 1'b0;
        emergency_ready= 1'b0;

        @(negedge clk);
        apply_reset;
        idle(2);

        $display("\n=== T1: reset state ===");
        check_dens(0,0,0,0, "T1 densities zero after reset");
        check(emergency_valid    === 1'b0, "T1 emergency_valid low after reset");
        check(emergency_overflow === 1'b0, "T1 emergency_overflow low after reset");
        check(density_update     === 1'b0, "T1 density_update low after reset");

        $display("\n=== T2: bytes before header are ignored ===");
        send_byte(8'h00, 1);
        send_byte(8'h5A, 1);
        send_byte(8'hFF, 1);
        send_byte(8'h12, 1);
        send_byte(8'hA4, 1);   // near-miss header
        send_byte(8'hA6, 1);   // near-miss header
        idle(2);
        check_dens(0,0,0,0, "T2 junk bytes do not change densities");
        check_updates("T2 junk bytes produce no density_update");

        $display("\n=== T3: valid packet, header + density extraction ===");
        // N=3 S=2 E=1 W=0  -> 8'b11_10_01_00 = E4
        send_packet(8'hA5, 8'hE4, 8'h00, 8'hE4, 1);
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T3 density_update asserted after valid packet");
        check_dens(3,2,1,0, "T3 N=3 S=2 E=1 W=0 extracted");
        check(emergency_valid === 1'b0, "T3 no emergency when valid bit clear");
        @(negedge clk);
        check(density_update === 1'b0, "T3 density_update lasts exactly one clock");
        idle(2);
        check_updates("T3 exactly one density_update pulse");

        $display("\n=== T4: invalid checksum rejected ===");
        send_packet(8'hA5, 8'h1B, 8'h00, 8'h1A, 1);   // correct would be 1B
        check(density_update === 1'b0, "T4 no density_update on bad checksum");
        check_dens(3,2,1,0, "T4 densities unchanged on bad checksum");
        idle(2);
        check_updates("T4 no pulse generated by bad checksum");
        // bad checksum with emergency bit set must not raise emergency
        send_packet(8'hA5, 8'h1B, 8'h80, 8'h00, 1);
        idle(2);
        check(emergency_valid === 1'b0, "T4 bad-checksum emergency not latched");
        check_dens(3,2,1,0, "T4 densities still unchanged");

        $display("\n=== T5: recovery after invalid packet ===");
        // 8'h1B = 00_01_10_11 -> N=0 S=1 E=2 W=3
        send_packet(8'hA5, 8'h1B, 8'h00, 8'h1B, 1);
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T5 valid packet accepted after invalid one");
        check_dens(0,1,2,3, "T5 N=0 S=1 E=2 W=3 extracted");
        idle(2);
        check_updates("T5 pulse count correct");

        $display("\n=== T6: non-zero reserved bits rejected ===");
        // reserved bit0 set, checksum correct (E4 ^ 01 = E5), no emergency
        send_packet(8'hA5, 8'hE4, 8'h01, 8'hE5, 1);
        check(density_update === 1'b0, "T6 no update when reserved bit0 set");
        check_dens(0,1,2,3, "T6 densities unchanged (reserved bit0)");
        // reserved bit4 set with emergency valid bit, checksum correct
        send_packet(8'hA5, 8'hE4, 8'h90, 8'h74, 1);
        check(density_update === 1'b0, "T6 no update when reserved bit4 set");
        check(emergency_valid === 1'b0, "T6 emergency not latched on reserved error");
        check_dens(0,1,2,3, "T6 densities unchanged (reserved bit4)");
        idle(2);
        check_updates("T6 no pulses from reserved-bit packets");

        $display("\n=== T7: recovery after reserved-bit rejection ===");
        send_packet(8'hA5, 8'hE4, 8'h00, 8'hE4, 1);
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T7 valid packet accepted after reserved error");
        check_dens(3,2,1,0, "T7 densities updated");
        idle(2);
        check_updates("T7 pulse count correct");

        $display("\n=== T8: A5 inside payload is data, not a header ===");
        // A5 = 10_10_01_01 -> N=2 S=2 E=1 W=1
        send_packet(8'hA5, 8'hA5, 8'h00, 8'hA5, 1);
        exp_updates = exp_updates + 1;
        check_dens(2,2,1,1, "T8 density byte A5 decoded as data");
        idle(2);
        check_updates("T8 single pulse");

        $display("\n=== T9: emergency latched, held, direction decode ===");
        for (k = 0; k < 4; k = k + 1) begin
            send_emergency_packet(k[1:0]);
            check(emergency_valid === 1'b1, "T9 emergency_valid asserted");
            check(emergency_direction === k[1:0],
                  "T9 emergency direction decoded (N=0,S=1,E=2,W=3)");
            check_dens(1,1,2,2, "T9 density updated by emergency packet");
            idle(6);
            check(emergency_valid === 1'b1, "T9 emergency_valid held without ready");
            check(emergency_direction === k[1:0], "T9 direction held without ready");
            check(emergency_overflow === 1'b0, "T9 no overflow");
            ready_pulse;
            check(emergency_valid === 1'b0, "T9 emergency_valid cleared by ready");
            idle(1);
        end
        check_updates("T9 pulse count correct");

        $display("\n=== T10: ready already high when emergency arrives ===");
        emergency_ready = 1'b1;
        send_emergency_packet(2'b10);
        check(emergency_valid === 1'b1, "T10 emergency_valid seen for a clock");
        check(emergency_direction === 2'b10, "T10 direction East");
        @(negedge clk);
        check(emergency_valid === 1'b0, "T10 emergency_valid drops after handshake");
        emergency_ready = 1'b0;
        idle(2);
        check_updates("T10 pulse count correct");

        $display("\n=== T11: consecutive back-to-back packets ===");
        send_packet(8'hA5, 8'h1B, 8'h00, 8'h1B, 0);   // 0,1,2,3
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T11 packet 1 update pulse");
        check_dens(0,1,2,3, "T11 packet 1 densities");
        send_packet(8'hA5, 8'hB1, 8'h00, 8'hB1, 0);   // 2,3,0,1
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T11 packet 2 update pulse");
        check_dens(2,3,0,1, "T11 packet 2 densities");
        send_packet(8'hA5, 8'h4E, 8'h00, 8'h4E, 0);   // 1,0,3,2
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T11 packet 3 update pulse");
        check_dens(1,0,3,2, "T11 packet 3 densities");
        idle(3);
        check_updates("T11 three pulses for three packets");

        $display("\n=== T12: invalid packet between valid ones (back-to-back) ===");
        send_packet(8'hA5, 8'hE4, 8'h00, 8'hE4, 0);   // valid 3,2,1,0
        exp_updates = exp_updates + 1;
        check_dens(3,2,1,0, "T12 first valid packet");
        send_packet(8'hA5, 8'h1B, 8'h00, 8'h00, 0);   // bad checksum
        check(density_update === 1'b0, "T12 bad packet gives no pulse");
        check_dens(3,2,1,0, "T12 densities held through bad packet");
        send_packet(8'hA5, 8'hB1, 8'h00, 8'hB1, 0);   // valid 2,3,0,1
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T12 recovered immediately");
        check_dens(2,3,0,1, "T12 densities after recovery");
        idle(3);
        check_updates("T12 pulse count correct");

        $display("\n=== T13: emergency overflow ===");
        send_emergency_packet(2'b01);                  // South, pending
        check(emergency_valid === 1'b1, "T13 first emergency pending");
        check(emergency_direction === 2'b01, "T13 first emergency South");
        check(emergency_overflow === 1'b0, "T13 no overflow yet");
        idle(2);
        send_packet(8'hA5, 8'hB1, 8'hC0, (8'hB1 ^ 8'hC0), 1); // East, 2nd emerg
        exp_updates = exp_updates + 1;
        check(density_update === 1'b1, "T13 second packet still updates densities");
        check_dens(2,3,0,1, "T13 densities from second packet");
        check(emergency_overflow === 1'b1, "T13 overflow flag set");
        check(emergency_valid === 1'b1, "T13 first request still pending");
        check(emergency_direction === 2'b01, "T13 first direction not overwritten");
        idle(3);
        send_packet(8'hA5, 8'hE4, 8'h00, 8'hE4, 1);   // normal packet
        exp_updates = exp_updates + 1;
        check(emergency_overflow === 1'b1, "T13 overflow is sticky");
        idle(2);
        ready_pulse;
        check(emergency_valid === 1'b0, "T13 pending request served by ready");
        check(emergency_overflow === 1'b1, "T13 overflow survives handshake");
        idle(2);
        check_updates("T13 pulse count correct");

        $display("\n=== T14: reset clears everything, mid-packet reset ===");
        send_emergency_packet(2'b11);                  // pending West
        check(emergency_valid === 1'b1, "T14 emergency pending before reset");
        apply_reset;
        check(emergency_valid    === 1'b0, "T14 reset clears emergency_valid");
        check(emergency_overflow === 1'b0, "T14 reset clears emergency_overflow");
        check_dens(0,0,0,0, "T14 reset clears densities");
        // partial packet, reset, then remaining bytes must be ignored
        send_byte(8'hA5, 1);
        send_byte(8'h1B, 1);
        apply_reset;
        send_byte(8'h00, 1);
        send_byte(8'h1B, 1);
        idle(3);
        check_dens(0,0,0,0, "T14 leftover bytes ignored after mid-packet reset");
        check_updates("T14 no pulse from leftover bytes");
        send_packet(8'hA5, 8'hB1, 8'h00, 8'hB1, 1);
        exp_updates = exp_updates + 1;
        check_dens(2,3,0,1, "T14 normal operation after reset");
        idle(2);
                check_updates("T14 pulse count correct");

        $display("\n=== T15: Python-generated CrossFlow packet ===");

        // Exact packet generated by the Python pipeline:
        // A5 40 00 40
        // N=1 (Medium), S=0 (Low), E=0 (Low), W=0 (Low)

        send_packet(8'hA5, 8'h40, 8'h00, 8'h40, 1);
        exp_updates = exp_updates + 1;

        check(density_update === 1'b1,
              "T15 Python packet accepted");

        check_dens(1,0,0,0,
                   "T15 Python densities decoded correctly");

        check(emergency_valid === 1'b0,
              "T15 no emergency in Python packet");

        idle(2);
        check_updates("T15 exactly one density_update pulse");

        $display("\n=== Global check ===");
        check(wide_pulse_err === 1'b0, "G1 density_update never wider than 1 clock");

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
        #200000;
        $display("[FAIL] Watchdog timeout");
        $finish;
    end

endmodule