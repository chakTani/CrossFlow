`timescale 1ns / 1ps
//==============================================================================
// Testbench : tb_crossflow_top   (Verilog-2001, Vivado 2018.2 xsim)
//
// Reduced timing so that one "second" is 80 clocks and one UART byte is
// exactly one "second" (BAUD_RATE = 10, CLKS_PER_BIT = 8):
//
//     CLK_FREQ_HZ = 80, BAUD_RATE = 10   -> 4-byte packet = 320 clocks = 4 s
//     YELLOW = 1 s, ALL_RED = 1 s, PED_WALK = 5 s, PED_CLEARANCE = 1 s
//
// A slow UART (e.g. CLK_FREQ_HZ = 10, BAUD_RATE = 1) makes a packet last 40 s,
// longer than a whole vehicle phase, so stacking several emergency packets
// inside one green (needed for the overflow test) would be impossible.
// PED_WALK = 5 s (> one packet) lets an emergency packet arrive entirely
// inside a WALK interval.
//
// Stimulus is driven on the falling clock edge; monitors sample on the rising
// edge. Hierarchical references (dut.<wire>, dut.u_fsm.state, ...) are used
// for observation only.
//==============================================================================
module tb_crossflow_top;

    //--------------------------------------------------------------------------
    // Test configuration
    //--------------------------------------------------------------------------
    localparam integer CLK_FREQ_HZ = 80;
    localparam integer BAUD_RATE   = 10;
    localparam integer YELLOW_S    = 1;
    localparam integer ALL_RED_S   = 1;
    localparam integer WALK_S      = 5;
    localparam integer CLEAR_S     = 1;
    localparam integer BIT_CLKS    = CLK_FREQ_HZ / BAUD_RATE;
    localparam integer TO          = 8000;   // generic wait timeout (clocks)

    localparam [1:0] RED = 2'b00;
    localparam [1:0] YEL = 2'b01;
    localparam [1:0] GRN = 2'b10;

    localparam [2:0] ST_ALL_RED  = 3'd2;
    localparam [2:0] ST_PED_WALK = 3'd5;
    localparam [2:0] ST_PED_CLR  = 3'd6;

    // Densities used for all packets after the first: N=3 S=2 E=1 W=0
    //   ns_demand = 5, ew_demand = 1   -> NS preferred, G(NS)=25 s, G(EW)=13 s
    localparam [7:0] DENS_A = 8'hE4;

    // Emergency bytes {valid, direction, 5'b0}
    localparam [7:0] EM_NORTH = 8'h80;   // dir 00 -> NS
    localparam [7:0] EM_SOUTH = 8'hA0;   // dir 01 -> NS
    localparam [7:0] EM_EAST  = 8'hC0;   // dir 10 -> EW
    localparam [7:0] EM_WEST  = 8'hE0;   // dir 11 -> EW

    //--------------------------------------------------------------------------
    // DUT signals
    //--------------------------------------------------------------------------
    reg        clk;
    reg        reset;
    reg        uart_rx;
    reg        pedestrian_request;

    wire [1:0] ns_light;
    wire [1:0] ew_light;
    wire       ped_walk;
    wire       emergency_overflow;

    crossflow_top #(
        .CLK_FREQ_HZ            (CLK_FREQ_HZ),
        .BAUD_RATE              (BAUD_RATE),
        .YELLOW_DURATION        (YELLOW_S),
        .ALL_RED_DURATION       (ALL_RED_S),
        .PED_WALK_DURATION      (WALK_S),
        .PED_CLEARANCE_DURATION (CLEAR_S)
    ) dut (
        .clk                (clk),
        .reset              (reset),
        .uart_rx            (uart_rx),
        .pedestrian_request (pedestrian_request),
        .ns_light           (ns_light),
        .ew_light           (ew_light),
        .ped_walk           (ped_walk),
        .emergency_overflow (emergency_overflow)
    );

    // 100 MHz simulation clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // Bookkeeping
    //--------------------------------------------------------------------------
    integer pass_count;
    integer fail_count;
    reg     timed_out;

    //--------------------------------------------------------------------------
    // Always-on safety / protocol monitors (sample on rising edge)
    //--------------------------------------------------------------------------
    reg        mon_en;
    reg        mon_init;
    reg  [1:0] ns_prev, ew_prev;
    reg        walk_prev;
    reg  [2:0] st_prev;
    reg        ts_prev;
    reg  [5:0] dur_prev;
    reg        eack_prev, pack_prev, du_prev;

    integer err_x, err_both_green, err_encoding, err_walk_red, err_ped_state;
    integer err_seq, err_no_allred, err_walk_entry, err_tstart, err_tload;

    integer ns_g_cnt, ew_g_cnt, walk_cnt, clr_cnt;
    integer last_ns_g, last_ew_g, last_walk_g, last_clr_g;
    integer ns_g_ints, ew_g_ints, walk_ints;
    integer emerg_acks, ped_acks, uart_bytes, dens_updates;

    always @(posedge clk) begin
        // ---- event counters (always on) ----
        if (dut.uart_data_valid === 1'b1)
            uart_bytes = uart_bytes + 1;
        if (dut.density_update === 1'b1 && du_prev !== 1'b1)
            dens_updates = dens_updates + 1;
        if (dut.emergency_ack === 1'b1 && eack_prev !== 1'b1)
            emerg_acks = emerg_acks + 1;
        if (dut.pedestrian_ack === 1'b1 && pack_prev !== 1'b1)
            ped_acks = ped_acks + 1;
        du_prev   = dut.density_update;
        eack_prev = dut.emergency_ack;
        pack_prev = dut.pedestrian_ack;

        // ---- safety monitors ----
        if (mon_en) begin
            if ((^{ns_light, ew_light, ped_walk}) === 1'bx)
                err_x = err_x + 1;
            if (ns_light === 2'b11 || ew_light === 2'b11)
                err_encoding = err_encoding + 1;
            if (ns_light === GRN && ew_light === GRN)
                err_both_green = err_both_green + 1;
            if (ped_walk === 1'b1 && (ns_light !== RED || ew_light !== RED))
                err_walk_red = err_walk_red + 1;
            if ((dut.u_fsm.state === ST_PED_WALK || dut.u_fsm.state === ST_PED_CLR)
                && (ns_light !== RED || ew_light !== RED))
                err_ped_state = err_ped_state + 1;

            if (mon_init) begin
                // Illegal single-phase light sequences
                if ((ns_prev === GRN && ns_light === RED) ||
                    (ns_prev === RED && ns_light === YEL) ||
                    (ns_prev === YEL && ns_light === GRN) ||
                    (ew_prev === GRN && ew_light === RED) ||
                    (ew_prev === RED && ew_light === YEL) ||
                    (ew_prev === YEL && ew_light === GRN))
                    err_seq = err_seq + 1;
                // A phase may not become non-red in the cycle right after
                // the other phase was non-red (needs an all-red cycle)
                if ((ns_prev !== RED && ew_light !== RED) ||
                    (ew_prev !== RED && ns_light !== RED))
                    err_no_allred = err_no_allred + 1;
                // WALK may only start from an all-red intersection
                if (ped_walk === 1'b1 && walk_prev !== 1'b1 &&
                    (ns_prev !== RED || ew_prev !== RED))
                    err_walk_entry = err_walk_entry + 1;
                // Every FSM state entry must come with timer_start
                if (dut.u_fsm.state !== st_prev && dut.timer_start !== 1'b1)
                    err_tstart = err_tstart + 1;
                // The timer must have loaded the duration the FSM requested
                if (ts_prev === 1'b1 && dut.u_timer.seconds_remaining !== dur_prev)
                    err_tload = err_tload + 1;
            end

            // ---- interval measurements (clocks spent in each condition) ----
            if (ns_light === GRN) ns_g_cnt = ns_g_cnt + 1;
            else if (ns_g_cnt != 0) begin
                last_ns_g = ns_g_cnt; ns_g_cnt = 0; ns_g_ints = ns_g_ints + 1;
            end
            if (ew_light === GRN) ew_g_cnt = ew_g_cnt + 1;
            else if (ew_g_cnt != 0) begin
                last_ew_g = ew_g_cnt; ew_g_cnt = 0; ew_g_ints = ew_g_ints + 1;
            end
            if (ped_walk === 1'b1) walk_cnt = walk_cnt + 1;
            else if (walk_cnt != 0) begin
                last_walk_g = walk_cnt; walk_cnt = 0; walk_ints = walk_ints + 1;
            end
            if (dut.u_fsm.state === ST_PED_CLR) clr_cnt = clr_cnt + 1;
            else if (clr_cnt != 0) begin
                last_clr_g = clr_cnt; clr_cnt = 0;
            end

            ns_prev   = ns_light;
            ew_prev   = ew_light;
            walk_prev = ped_walk;
            st_prev   = dut.u_fsm.state;
            ts_prev   = dut.timer_start;
            dur_prev  = dut.timer_duration;
            mon_init  = 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // Helper tasks
    //--------------------------------------------------------------------------
    task check;
        input          cond;
        input [8*60:1] name;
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

    // A state lasts (seconds * CLK_FREQ_HZ) clocks plus 2 clocks of
    // timer/FSM latency; allow 0..+4 clocks.
    task check_secs;
        input integer  actual;
        input integer  secs;
        input [8*60:1] name;
        begin
            check((actual >= secs * CLK_FREQ_HZ) &&
                  (actual <= secs * CLK_FREQ_HZ + 4), name);
        end
    endtask

    task wait_cycles;
        input integer n;
        begin
            repeat (n) @(negedge clk);
        end
    endtask

    task wait_ns_green;
        input integer limit;
        integer n;
        begin
            n = 0;
            while (ns_light !== GRN && n < limit) begin
                @(negedge clk);
                n = n + 1;
            end
            timed_out = (ns_light !== GRN);
        end
    endtask

    task wait_ew_green;
        input integer limit;
        integer n;
        begin
            n = 0;
            while (ew_light !== GRN && n < limit) begin
                @(negedge clk);
                n = n + 1;
            end
            timed_out = (ew_light !== GRN);
        end
    endtask

    task wait_walk;
        input integer limit;
        integer n;
        begin
            n = 0;
            while (ped_walk !== 1'b1 && n < limit) begin
                @(negedge clk);
                n = n + 1;
            end
            timed_out = (ped_walk !== 1'b1);
        end
    endtask

    // 8N1, LSB first, one bit = BIT_CLKS clocks, back-to-back frames
    task send_uart_byte;
        input [7:0] b;
        integer i;
        begin
            uart_rx = 1'b0;
            repeat (BIT_CLKS) @(negedge clk);
            for (i = 0; i < 8; i = i + 1) begin
                uart_rx = b[i];
                repeat (BIT_CLKS) @(negedge clk);
            end
            uart_rx = 1'b1;
            repeat (BIT_CLKS) @(negedge clk);
        end
    endtask

    task send_packet_raw;
        input [7:0] h;
        input [7:0] d;
        input [7:0] e;
        input [7:0] c;
        begin
            send_uart_byte(h);
            send_uart_byte(d);
            send_uart_byte(e);
            send_uart_byte(c);
        end
    endtask

    // Well-formed packet: header A5, checksum = density ^ emergency
    task send_packet;
        input [7:0] d;
        input [7:0] e;
        begin
            send_packet_raw(8'hA5, d, e, d ^ e);
        end
    endtask

    //--------------------------------------------------------------------------
    // Main test sequence
    //--------------------------------------------------------------------------
    reg all_red_ok;

    initial begin
        pass_count = 0;  fail_count = 0;  timed_out = 1'b0;
        mon_en = 1'b0;   mon_init = 1'b0;
        ns_prev = RED;   ew_prev = RED;   walk_prev = 1'b0;
        st_prev = 3'd0;  ts_prev = 1'b0;  dur_prev = 6'd0;
        eack_prev = 1'b0; pack_prev = 1'b0; du_prev = 1'b0;
        err_x = 0; err_both_green = 0; err_encoding = 0; err_walk_red = 0;
        err_ped_state = 0; err_seq = 0; err_no_allred = 0; err_walk_entry = 0;
        err_tstart = 0; err_tload = 0;
        ns_g_cnt = 0; ew_g_cnt = 0; walk_cnt = 0; clr_cnt = 0;
        last_ns_g = 0; last_ew_g = 0; last_walk_g = 0; last_clr_g = 0;
        ns_g_ints = 0; ew_g_ints = 0; walk_ints = 0;
        emerg_acks = 0; ped_acks = 0; uart_bytes = 0; dens_updates = 0;

        reset              = 1'b1;
        uart_rx            = 1'b1;
        pedestrian_request = 1'b0;

        repeat (4) @(negedge clk);

        //----------------------------------------------------------------------
        $display("\n=== T1: reset state ===");
        check(ns_light === RED && ew_light === RED && ped_walk === 1'b0,
              "T1 all red and no WALK while in reset");
        check(emergency_overflow === 1'b0, "T1 emergency_overflow low in reset");

        reset  = 1'b0;
        mon_en = 1'b1;

        //----------------------------------------------------------------------
        $display("\n=== T2: initial ALL_RED hold ===");
        all_red_ok = 1'b1;
        repeat (60) begin
            @(negedge clk);
            if (ns_light !== RED || ew_light !== RED || ped_walk !== 1'b0)
                all_red_ok = 1'b0;
        end
        check(all_red_ok, "T2 intersection stays all red during startup");

        //----------------------------------------------------------------------
        $display("\n=== T3: first green (no density yet) ===");
        wait_ew_green(400);
        check(!timed_out, "T3 first green arrives after ALL_RED");
        check(ew_light === GRN && ns_light === RED,
              "T3 tie (0 vs 0) alternates from NS to EW first");
        check(dut.green_duration === 6'd10, "T3 zero demand gives 10 s green");

        //----------------------------------------------------------------------
        $display("\n=== T4: valid UART packet reaches the parser ===");
        send_packet(DENS_A, 8'h00);
        wait_cycles(4);
        check(uart_bytes == 4, "T4 UART delivered 4 bytes");
        check(dens_updates == 1, "T4 one density_update for one packet");
        check(dut.density_north === 2'd3 && dut.density_south === 2'd2 &&
              dut.density_east  === 2'd1 && dut.density_west  === 2'd0,
              "T4 parser densities N=3 S=2 E=1 W=0");
        check(dut.ns_demand === 3'd5 && dut.ew_demand === 3'd1,
              "T4 demand calculator ns=5 ew=1");
        check(dut.selected_phase === 1'b0, "T4 selector picks NS (higher demand)");
        check(dut.parser_emergency_valid === 1'b0 && emergency_overflow === 1'b0,
              "T4 no emergency from a non-emergency packet");

        //----------------------------------------------------------------------
        $display("\n=== T5: invalid packet rejected end-to-end (back-to-back) ===");
        send_packet_raw(8'hA5, 8'hFF, 8'h00, 8'h00);   // checksum should be FF
        wait_cycles(4);
        check(uart_bytes == 8, "T5 consecutive packet bytes all received");
        check(dens_updates == 1, "T5 bad checksum gives no density_update");
        check(dut.density_north === 2'd3 && dut.density_south === 2'd2 &&
              dut.density_east  === 2'd1 && dut.density_west  === 2'd0,
              "T5 densities unchanged after bad checksum");

        //----------------------------------------------------------------------
        $display("\n=== T6: density-driven phase selection ===");
        wait_ns_green(TO);
        check(!timed_out, "T6 NS green follows EW green");
        check_secs(last_ew_g, 10, "T6 first EW green lasted 10 s (G for P=0)");
        check(dut.green_duration === 6'd25, "T6 NS green duration 25 s (P=5)");
        check(ew_light === RED, "T6 EW is red while NS is green");

        //----------------------------------------------------------------------
        $display("\n=== T7: pedestrian + 3 emergency packets during NS green ===");
        pedestrian_request = 1'b1;
        @(negedge clk);
        pedestrian_request = 1'b0;
        wait_cycles(2);
        check(dut.pedestrian_pending === 1'b1, "T7 pedestrian request latched");

        send_packet(DENS_A, EM_EAST);                  // #1 -> EW
        wait_cycles(4);
        check(dut.emergency_pending === 1'b1 && dut.emergency_phase === 1'b1,
              "T7 emergency #1 (East) pending in manager, phase EW");
        check(dut.parser_emergency_valid === 1'b0,
              "T7 #1 accepted by manager (parser valid released)");
        check(emergency_overflow === 1'b0, "T7 no overflow after first emergency");

        send_packet(DENS_A, EM_SOUTH);                 // #2 -> NS, held in parser
        wait_cycles(4);
        check(dut.parser_emergency_valid === 1'b1 &&
              dut.parser_emergency_direction === 2'b01,
              "T7 #2 (South) held in parser while manager busy");
        check(dut.emergency_phase === 1'b1,
              "T7 manager still holds emergency #1");
        check(emergency_overflow === 1'b0, "T7 no overflow with one held request");

        send_packet(DENS_A, EM_WEST);                  // #3 -> overflow
        wait_cycles(4);
        check(emergency_overflow === 1'b1, "T7 third emergency sets overflow");
        check(dut.parser_emergency_valid === 1'b1 &&
              dut.parser_emergency_direction === 2'b01,
              "T7 held request #2 not overwritten by #3");
        check(dut.emergency_phase === 1'b1,
              "T7 manager's request #1 not overwritten");
        check(uart_bytes == 20 && dens_updates == 4,
              "T7 consecutive packets: 20 bytes, 4 valid updates");

        //----------------------------------------------------------------------
        $display("\n=== T8: emergency priority over density and pedestrian ===");
        wait_ew_green(TO);
        check(!timed_out, "T8 EW green granted to emergency #1");
        check(walk_ints == 0 && ped_walk === 1'b0,
              "T8 pedestrian NOT served before the emergency");
        check_secs(last_ns_g, 25, "T8 preceding NS green lasted 25 s");
        wait_cycles(4);
        check(emerg_acks == 1, "T8 FSM acknowledged emergency #1");
        check(dut.green_duration === 6'd13,
              "T8 green time uses emergency phase demand (EW=1 -> 13 s)");
        check(dut.pedestrian_pending === 1'b1, "T8 pedestrian still pending");
        check(dut.emergency_pending === 1'b1 && dut.emergency_phase === 1'b0 &&
              dut.parser_emergency_valid === 1'b0,
              "T8 held emergency #2 promoted into manager (NS)");

        wait_ns_green(TO);
        check(!timed_out, "T8 NS green granted to emergency #2");
        check_secs(last_ew_g, 13, "T8 emergency EW green lasted 13 s");
        check(walk_ints == 0 && ped_walk === 1'b0,
              "T8 pedestrian still waiting while emergency queued");
        wait_cycles(4);
        check(emerg_acks == 2, "T8 FSM acknowledged emergency #2");
        check(dut.emergency_pending === 1'b0,
              "T8 no emergency pending after #2 served");

        //----------------------------------------------------------------------
        $display("\n=== T9: pedestrian served; WALK not interrupted ===");
        wait_walk(TO);
        check(!timed_out, "T9 WALK starts once no emergency is pending");
        check(ns_light === RED && ew_light === RED,
              "T9 both vehicle phases red during WALK");
        check_secs(last_ns_g, 25, "T9 preceding NS green lasted 25 s");
        wait_cycles(4);
        check(ped_acks == 1 && dut.pedestrian_pending === 1'b0,
              "T9 pedestrian request acknowledged and cleared");

        // Emergency #4 arrives entirely inside the WALK interval
        send_packet(DENS_A, EM_WEST);
        wait_cycles(4);
        check(ped_walk === 1'b1, "T9 WALK still active after emergency arrives");
        check(ns_light === RED && ew_light === RED,
              "T9 vehicle phases still red during WALK");
        check(dut.emergency_pending === 1'b1 && dut.emergency_phase === 1'b1,
              "T9 emergency #4 queued (EW) during WALK");

        //----------------------------------------------------------------------
        $display("\n=== T10: queued emergency served after safe pedestrian end ===");
        wait_ew_green(TO);
        check(!timed_out, "T10 EW green granted after WALK and clearance");
        check_secs(last_walk_g, WALK_S, "T10 WALK ran full duration (5 s)");
        check_secs(last_clr_g, CLEAR_S, "T10 clearance ran full duration (1 s)");
        check(walk_ints == 1, "T10 WALK was a single uninterrupted interval");
        wait_cycles(4);
        check(emerg_acks == 3, "T10 FSM acknowledged emergency #4");
        check(dut.green_duration === 6'd13, "T10 emergency green 13 s");

        //----------------------------------------------------------------------
        $display("\n=== T11: dropped emergency not served; overflow sticky ===");
        wait_ns_green(TO);
        check(!timed_out, "T11 density-based NS green after emergencies");
        check_secs(last_ew_g, 13, "T11 emergency #4 EW green lasted 13 s");
        wait_cycles(4);
        check(emerg_acks == 3, "T11 overflowed emergency #3 was never served");
        check(dut.emergency_pending === 1'b0 &&
              dut.parser_emergency_valid === 1'b0,
              "T11 no emergency left pending anywhere");
        check(ew_g_ints == 3 && ns_g_ints == 2,
              "T11 green counts: EW=3 (first,#1,#4), NS=2 (density,#2)");
        check(emergency_overflow === 1'b1, "T11 emergency_overflow still set");

        //----------------------------------------------------------------------
        $display("\n=== T12: safety monitors over the whole run ===");
        check(err_x == 0,          "T12 no X/Z on light or WALK outputs");
        check(err_encoding == 0,   "T12 light encoding 2'b11 never used");
        check(err_both_green == 0, "T12 NS and EW never green together");
        check(err_walk_red == 0,   "T12 WALK only with both vehicle phases red");
        check(err_ped_state == 0,  "T12 vehicles red in WALK and CLEARANCE");
        check(err_seq == 0,        "T12 green->yellow->red sequence respected");
        check(err_no_allred == 0,  "T12 all-red between every phase change");
        check(err_walk_entry == 0, "T12 WALK entered only from all red");
        check(err_tstart == 0,     "T12 timer_start on every FSM state entry");
        check(err_tload == 0,      "T12 timer loaded requested duration");
        check(ped_acks == 1,       "T12 exactly one pedestrian service");

        //----------------------------------------------------------------------
        $display("\n=== T13: reset recovery ===");
        mon_en = 1'b0;                       // reset may legally cut a phase
        reset  = 1'b1;
        repeat (3) @(negedge clk);
        check(ns_light === RED && ew_light === RED && ped_walk === 1'b0,
              "T13 outputs all red after mid-run reset");
        check(emergency_overflow === 1'b0, "T13 reset clears emergency_overflow");
        check(dut.emergency_pending === 1'b0 && dut.pedestrian_pending === 1'b0 &&
              dut.parser_emergency_valid === 1'b0,
              "T13 reset clears pending requests");
        check(dut.density_north === 2'd0 && dut.density_south === 2'd0 &&
              dut.density_east  === 2'd0 && dut.density_west  === 2'd0,
              "T13 reset clears densities");
        check(dut.u_fsm.state === ST_ALL_RED, "T13 FSM back in ALL_RED");
        reset = 1'b0;
        wait_ew_green(400);
        check(!timed_out && ns_light === RED,
              "T13 normal start-up sequence resumes (EW green first)");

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

    // Watchdog: whole run is roughly 14,000 clocks (140 us)
    initial begin
        #2000000;
        $display("[FAIL] Watchdog timeout");
        $finish;
    end

endmodule