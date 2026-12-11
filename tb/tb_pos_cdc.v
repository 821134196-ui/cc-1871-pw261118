//==============================================================================
// tb_pos_cdc : self-checking testbench for pos_cdc_top.
//
//   * The generator drives A/B with the exact sequences
//       forward : 00 -> 01 -> 11 -> 10 -> 00
//       reverse : 00 -> 10 -> 11 -> 01 -> 00
//     plus independent Z pulses, one Z+edge same-sample case and one illegal
//     double-bit jump.
//   * A clock generator runs separate sample/report clocks; three phases use
//     different clock ratios (4:1, 2:1 and 1:2).
//   * The panel stops accepting for exactly 6 report clocks while sampling
//     continues; after rdy re-asserts the testbench measures in how many
//     report clocks a valid output carrying the current absolute position
//     appears (must be <= 8).
//   * A directed overflow burst checks that data loss is explicitly marked
//     with the overflow flag.
//   * A behavioral reference model logs every raw event into an expected
//     queue; the report-domain monitor checks absolute positions, event
//     ordering and that home / error entries are never silently merged.
//==============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_pos_cdc;

    localparam POS_W   = 16;
    localparam QDEPTH  = 256;

    //--------------------------------------------------------------------------
    // clocks / reset / DUT wiring
    //--------------------------------------------------------------------------
    reg s_clk = 1'b0;
    reg r_clk = 1'b0;
    reg rst_n = 1'b0;
    reg clocks_on = 1'b1;

    integer SPERIOD = 10;   // sample clock period
    integer RPERIOD = 40;   // report clock period

    always #(SPERIOD/2) s_clk = clocks_on ? ~s_clk : 1'b0;
    always #(RPERIOD/2) r_clk = clocks_on ? ~r_clk : 1'b0;

    reg ab_a_drv = 1'b0;
    reg ab_b_drv = 1'b0;
    reg z_drv    = 1'b0;
    reg panel_rdy = 1'b1;

    wire                   r_valid;
    wire signed [POS_W-1:0] r_position;
    wire                   r_home;
    wire                   r_err;
    wire                   r_overflow;
    wire                   fifo_full;

    pos_cdc_top #(.POS_W(POS_W)) dut (
        .rst_n      (rst_n),
        .s_clk      (s_clk),
        .ab_a       (ab_a_drv),
        .ab_b       (ab_b_drv),
        .z_index    (z_drv),
        .r_clk      (r_clk),
        .panel_rdy  (panel_rdy),
        .r_valid    (r_valid),
        .r_position (r_position),
        .r_home     (r_home),
        .r_err      (r_err),
        .r_overflow (r_overflow),
        .fifo_full  (fifo_full)
    );

    //--------------------------------------------------------------------------
    // reference model (runs on the sample clock, mirrors the decoder)
    //--------------------------------------------------------------------------
    reg [1:0] ref_ab_q   = 2'b00;
    reg       ref_z_d    = 1'b0;
    reg signed [POS_W-1:0] ref_pos = 0;

    reg [1:0] ab_sync_m = 2'b00, ab_sync_s = 2'b00;
    reg       z_sync_m  = 1'b0,  z_sync_s  = 1'b0;

    // expected-event queue: {home, err, position}
    reg        exp_home [0:QDEPTH-1];
    reg        exp_err  [0:QDEPTH-1];
    reg signed [POS_W-1:0] exp_pos [0:QDEPTH-1];
    integer    q_hp = 0, q_wp = 0, q_count = 0;

    integer qi;
    initial begin
        for (qi = 0; qi < QDEPTH; qi = qi + 1) begin
            exp_home[qi] = 1'b0;
            exp_err [qi] = 1'b0;
            exp_pos [qi] = {POS_W{1'b0}};
        end
    end

    integer    err_count   = 0;
    integer    checks      = 0;
    integer    ov_seen     = 0;
    integer    home_seen   = 0;
    integer    err_seen    = 0;
    integer    plain_seen  = 0;
    reg        check_en   = 1'b1;   // disabled during directed overflow segment
    reg        found_m;

    task exp_push(input h, input e, input signed [POS_W-1:0] p);
        begin
            if (q_count >= QDEPTH) begin
                $display("FAIL: expected queue overflow");
                err_count = err_count + 1;
            end else begin
                exp_home[q_wp] = h;
                exp_err [q_wp] = e;
                exp_pos [q_wp] = p;
                q_wp = (q_wp + 1) % QDEPTH;
                q_count = q_count + 1;
            end
        end
    endtask

    task exp_flush;
        begin
            q_hp    = 0;
            q_wp    = 0;
            q_count = 0;
        end
    endtask

    // head entry is a plain position event (not home / not error)
    function integer head_plain;
        input dummy;
        begin
            head_plain = (q_count != 0) &&
                         (!exp_home[q_hp] && !exp_err[q_hp]);
        end
    endfunction

    // discard the head entry
    task q_pop;
        begin
            q_hp = (q_hp + 1) % QDEPTH;
            q_count = q_count - 1;
        end
    endtask

    // synchronized versions of the raw inputs (reference)
    always @(posedge s_clk) begin
        ab_sync_m <= {ab_a_drv, ab_b_drv};
        ab_sync_s <= ab_sync_m;
        z_sync_m  <= z_drv;
        z_sync_s  <= z_sync_m;
    end

    // reference decoder + expected-event logging
    always @(posedge s_clk) begin : ref_decoder
        // transition classification
        reg step_p, step_up, ill, zedge;
        reg signed [POS_W-1:0] new_pos;
        if (rst_n) begin
            step_p = 1'b0; step_up = 1'b0; ill = 1'b0;
            case ({ref_ab_q, ab_sync_s})
                // same convention as DUT: 00->01->11->10->00 counts up
                4'b0001, 4'b0111, 4'b1110, 4'b1000:
                    begin step_p = 1'b1; step_up = 1'b1; end
                4'b0010, 4'b1101, 4'b1011, 4'b0100:
                    begin step_p = 1'b1; step_up = 1'b0; end
                4'b0011, 4'b1100, 4'b0110, 4'b1001:
                    ill = 1'b1;
                default: ;
            endcase

                zedge = z_sync_s & ~ref_z_d;
                if (zedge)
                    new_pos = 0;
                else if (step_p)
                    new_pos = step_up ? (ref_pos + 1) : (ref_pos - 1);
                else
                    new_pos = ref_pos;

                if (step_p | zedge)
                    exp_push(zedge, 1'b0, new_pos);
                if (ill)
                    exp_push(1'b0, 1'b1, ref_pos);

            ref_ab_q <= ab_sync_s;
            ref_z_d  <= z_sync_s;
            ref_pos  <= new_pos;
        end else begin
            ref_ab_q <= 2'b00;
            ref_z_d  <= 1'b0;
            ref_pos  <= 0;
        end
    end

    //--------------------------------------------------------------------------
    // report-domain monitor: one entry is consumed exactly when rdy is high
    //--------------------------------------------------------------------------
    always @(posedge r_clk) begin
        if (rst_n && panel_rdy && r_valid) begin
            if (r_overflow)
                ov_seen = ov_seen + 1;
            if (r_home) home_seen = home_seen + 1;
            if (r_err)  err_seen  = err_seen  + 1;
            if (!r_home && !r_err) plain_seen = plain_seen + 1;

            if (check_en) begin
                if (r_home || r_err) begin
                    // Flag events are never silently merged. Any plain events
                    // still queued ahead of the next flag were coalesced into
                    // an earlier position report, so skip them, but stop at the
                    // flag boundary.
                    while (head_plain(1'b0))
                        q_pop();
                    if (q_count == 0) begin
                        $display("FAIL [%0t]: unexpected flag entry home=%b err=%b",
                                 $time, r_home, r_err);
                        err_count = err_count + 1;
                    end else begin
                        if (exp_home[q_hp] !== r_home ||
                            exp_err [q_hp] !== r_err) begin
                            $display("FAIL [%0t]: flag boundary mismatch exp(h=%b e=%b) got(h=%b e=%b)",
                                     $time, exp_home[q_hp], exp_err[q_hp],
                                     r_home, r_err);
                            err_count = err_count + 1;
                        end
                        checks = checks + 1;
                        q_pop();
                    end
                end else begin
                    // Plain position entry: walk queued PLAIN events only
                    // (never cross a flag boundary) until the reported
                    // position is found. Coalescing may have swallowed the
                    // intermediate positions.
                    found_m = 1'b0;
                    if (!head_plain(1'b0)) begin
                        $display("FAIL [%0t]: unexpected plain entry pos=%0d",
                                 $time, r_position);
                        err_count = err_count + 1;
                    end else begin
                        while (head_plain(1'b0) && !found_m) begin
                            if (exp_pos[q_hp] === r_position)
                                found_m = 1'b1;
                            q_pop();
                        end
                        if (found_m)
                            checks = checks + 1;
                        else begin
                            $display("FAIL [%0t]: position %0d not found on expected path",
                                     $time, r_position);
                            err_count = err_count + 1;
                        end
                    end
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // capacity invariant: the report queue is an 8-deep FIFO. Its level must
    // never exceed 8 (the requested pending capacity). The single coalescing
    // register is a 1-stage merge buffer, not a queued report entry.
    //--------------------------------------------------------------------------
    always @(posedge s_clk) begin
        if (dut.s_rst_n && (dut.fifo_level > 8)) begin
            $display("FAIL [%0t]: report queue exceeded 8 pending entries (level=%0d)",
                     $time, dut.fifo_level);
            err_count = err_count + 1;
        end
    end

    //--------------------------------------------------------------------------
    // stimulus tasks
    //--------------------------------------------------------------------------
    task do_reset;
        begin
            rst_n     = 1'b0;
            panel_rdy = 1'b1;
            ab_a_drv  = 1'b0;
            ab_b_drv  = 1'b0;
            z_drv     = 1'b0;
            exp_flush();
            check_en  = 1'b1;
            @(posedge s_clk); @(posedge s_clk);
            @(posedge r_clk); @(posedge r_clk);
            @(posedge s_clk);
            rst_n = 1'b1;
            repeat (4) @(posedge s_clk);
        end
    endtask

    task set_ab(input a, input b);
        begin
            @(posedge s_clk);
            ab_a_drv = a;
            ab_b_drv = b;
            repeat (3) @(posedge s_clk);   // sync + decode + settle
        end
    endtask

    task fwd_step; // 00->01->11->10->00 : four valid forward edges
        begin
            set_ab(1'b0, 1'b1);
            set_ab(1'b1, 1'b1);
            set_ab(1'b1, 1'b0);
            set_ab(1'b0, 1'b0);
        end
    endtask

    task rev_step; // 00->10->11->01->00 : four valid reverse edges
        begin
            set_ab(1'b1, 1'b0);
            set_ab(1'b1, 1'b1);
            set_ab(1'b0, 1'b1);
            set_ab(1'b0, 1'b0);
        end
    endtask

    task illegal_jump(input [1:0] from, input [1:0] to);
        begin
            set_ab(from[1], from[0]);
            set_ab(to[1],   to[0]);     // both bits change: must flag error
            set_ab(1'b0, 1'b0);
        end
    endtask

    task z_pulse;
        begin
            @(posedge s_clk);
            z_drv = 1'b1;
            @(posedge s_clk);
            z_drv = 1'b0;
            repeat (4) @(posedge s_clk);
        end
    endtask

    // Z and a valid A/B edge captured by the same sample: must home from zero
    task z_with_edge;
        begin
            @(posedge s_clk);
            z_drv    = 1'b1;
            ab_a_drv = 1'b0;             // 00 -> 01 while Z is high
            ab_b_drv = 1'b1;
            @(posedge s_clk);
            z_drv    = 1'b0;
            repeat (4) @(posedge s_clk);
            ab_a_drv = 1'b0;
            ab_b_drv = 1'b0;
            repeat (3) @(posedge s_clk);
        end
    endtask

    task drain_reports;
        integer to;
        begin
            panel_rdy = 1'b1;
            to = 0;
            while (r_valid && to < 200) begin
                @(posedge r_clk);
                to = to + 1;
            end
            if (r_valid) begin
                $display("FAIL: drain timeout");
                err_count = err_count + 1;
            end
            @(posedge r_clk);
        end
    endtask

    // panel stops accepting for exactly 6 report clocks, then resumes;
    // measure report clocks until the current position is validly reported.
    task stall_and_resume_check(input integer motion_beats);
        integer i, beats, matched;
        begin
            @(posedge r_clk);
            panel_rdy = 1'b0;
            repeat (6) @(posedge r_clk); // six report clocks not accepting
            // keep generating motion while the panel is stalled
            for (i = 0; i < motion_beats; i = i + 1)
                set_ab(1'b0, 1'b1);      // single forward edges (00->01)
            panel_rdy = 1'b1;            // resume
            beats = 0; matched = 0;
            while (beats < 8 && !matched) begin
                @(posedge r_clk);
                beats = beats + 1;
                if (r_valid && !r_home && !r_err &&
                    r_position === ref_pos)
                    matched = 1;
            end
            if (!matched) begin
                $display("FAIL: current position %0d not reported within 8 report clocks",
                         ref_pos);
                err_count = err_count + 1;
            end else begin
                $display("  [ok] position %0d recovered after %0d report clock(s)",
                         ref_pos, beats);
            end
            checks = checks + 1;
            drain_reports();
        end
    endtask

    // directed overflow: fill FIFO with un-mergeable flag events, then keep
    // forcing them with no panel reads; data loss must be explicitly marked.
    task force_overflow;
        integer i;
        integer ov_before;     // global counter snapshot at task entry
        integer ov_local;
        begin
            drain_reports();
            check_en  = 1'b0;            // contents during loss are not comparable
            exp_flush();
            ov_before = ov_seen;         // isolate this phase's overflow count
            panel_rdy = 1'b0;
            $display("  [info] overflow: plain motion while panel halted (must coalesce)");
            // Repeated single forward edges are plain position events; the
            // coalescer must absorb them without any overflow marker.
            for (i = 0; i < 16; i = i + 1)
                set_ab(1'b0, 1'b1);
            ov_local = ov_seen - ov_before;
            if (ov_local != 0) begin
                $display("FAIL: plain coalesced motion raised overflow");
                err_count = err_count + 1;
            end else begin
                $display("  [ok] plain motion coalesced with no overflow (level=%0d)",
                         dut.fifo_level);
            end
            $display("  [info] overflow: sustained illegal-flag storm (panel halted)");
            // Illegal double-bit jumps cannot be coalesced and each forces a
            // FIFO push. With the panel halted the 8-deep FIFO must fill; the
            // excess flag events can only be signalled with the overflow bit.
            for (i = 0; i < 24; i = i + 1)
                illegal_jump(2'b00, 2'b11);
            if (!fifo_full) begin
                $display("  [info] FIFO not observed full at end of storm (level=%0d)",
                         dut.fifo_level);
            end
            $display("  [info] overflow: draining");
            panel_rdy = 1'b1;
            drain_reports();
            check_en = 1'b1;
            ov_local = ov_seen - ov_before;
            if (ov_local == 0) begin
                $display("FAIL: overflow burst produced no overflow marker");
                err_count = err_count + 1;
            end else begin
                $display("  [ok] overflow burst marked, %0d overflow entry(ies)", ov_local);
            end
            checks = checks + 1;
        end
    endtask

    //--------------------------------------------------------------------------
    // functional stimulus sequence (forward/reverse, pause, double Z, illegal)
    //--------------------------------------------------------------------------
    task functional_sequence;
        begin
            $display("  -- forward rotation x2 (expect +8)");
            fwd_step(); fwd_step();
            $display("  -- pause");
            repeat (4) @(posedge s_clk);
            $display("  -- reverse rotation x1 (expect +4)");
            rev_step();
            $display("  -- Z homing, then Z again (two independent home events)");
            z_pulse();
            fwd_step();                 // move away from zero: +4
            z_pulse();                  // second Z must re-home to zero
            $display("  -- Z and valid edge on the same sample (from zero)");
            z_with_edge();
            $display("  -- illegal double-bit jump (must error, no count)");
            illegal_jump(2'b00, 2'b11);
            $display("  -- mixed forward/reverse to check absolute position");
            fwd_step();
            rev_step();
            fwd_step();
            drain_reports();
            // Any events still queued must be plain position events that were
            // legitimately coalesced; every home/error flag must have been
            // reported (flags are never silently merged).
            begin : leftover_check
                integer k, idx, bad_flag;
                bad_flag = 0;
                idx = q_hp;
                for (k = 0; k < q_count; k = k + 1) begin
                    if (exp_home[idx] || exp_err[idx])
                        bad_flag = bad_flag + 1;
                    idx = (idx + 1) % QDEPTH;
                end
                if (bad_flag != 0) begin
                    $display("FAIL: %0d home/error event(s) never reported", bad_flag);
                    err_count = err_count + 1;
                end
            end
            if (r_valid === 1'b0)
                $display("  [ok] FIFO drained empty");
            // reference absolute position is independently tracked
            $display("  [info] reference final position = %0d", ref_pos);
        end
    endtask

    //--------------------------------------------------------------------------
    // test phases
    //--------------------------------------------------------------------------
    initial begin
        $display("================ tb_pos_cdc ================");

        // ---- phase 1: sample 4x faster than report ----
        SPERIOD = 10; RPERIOD = 40;
        $display("PHASE 1: s_clk:r_clk = 4:1");
        do_reset();
        functional_sequence();
        stall_and_resume_check(8);
        force_overflow();

        // ---- phase 2: sample 2x faster ----
        SPERIOD = 10; RPERIOD = 20;
        $display("PHASE 2: s_clk:r_clk = 2:1");
        do_reset();
        functional_sequence();
        stall_and_resume_check(6);

        // ---- phase 3: report 2x faster (CDC stress the other direction) ----
        SPERIOD = 20; RPERIOD = 10;
        $display("PHASE 3: s_clk:r_clk = 1:2");
        do_reset();
        functional_sequence();

        //----------------------------------------------------------------------
        repeat (4) @(posedge r_clk);
        $display("-------------------------------------------");
        $display("checks passed : %0d", checks);
        $display("entries seen  : plain=%0d home=%0d err=%0d overflow=%0d",
                 plain_seen, home_seen, err_seen, ov_seen);
        if (err_count == 0)
            $display("RESULT: PASS");
        else
            $display("RESULT: FAIL (%0d error(s))", err_count);
        clocks_on = 1'b0;
        if (err_count != 0) $fatal(1);
        $finish;
    end

    // safety timeout
    initial begin
        #2_000_000;
        $display("FAIL: global timeout");
        $fatal(1);
    end

endmodule
`default_nettype wire
