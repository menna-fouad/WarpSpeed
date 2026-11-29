`timescale 1ns/1ps
module sub_warp_counter_tb;
    logic clk, reset;
    logic fetch_valid;
    logic buffer_full;
    logic have_ready;
    logic [31:0] next_mask;
    logic [1:0] sub_warp_cycle;
    logic sub_warp_valid;
    logic sub_warp_last;

    int errors = 0;

    localparam logic [31:0] ALL = 32'hFFFF_FFFF;

    sub_warp_counter DUT (
        .clk(clk),
        .reset(reset),
        .fetch_valid(fetch_valid),
        .buffer_full(buffer_full),
        .have_ready(have_ready),
        .next_mask(next_mask),
        .sub_warp_cycle(sub_warp_cycle),
        .sub_warp_valid(sub_warp_valid),
        .sub_warp_last(sub_warp_last)
    );

    always #5 clk = ~clk;

    task automatic check(input string msg, input logic [1:0] exp_cycle, input logic exp_valid, input logic exp_last);
        $display("%s: cycle = %0d valid = %0b last = %0b", msg, sub_warp_cycle, sub_warp_valid, sub_warp_last);
        if (sub_warp_cycle !== exp_cycle || sub_warp_valid !== exp_valid || sub_warp_last !== exp_last) begin
            errors++;
            $display("FAIL | expected cycle = %0d valid = %0b last = %0b", exp_cycle, exp_valid, exp_last);
        end
    endtask

    task automatic tick();
        @(posedge clk); #1;
    endtask

    // Drive inputs on the negedge so they are stable for the next posedge
    task automatic drive(input logic fv, input logic hr, input logic bf);
        @(negedge clk);
        fetch_valid = fv;
        have_ready = hr;
        buffer_full = bf;
    endtask

    initial begin
        clk = 0;
        reset = 1;
        fetch_valid = 0;
        have_ready = 0;
        buffer_full = 0;
        next_mask = ALL;

        // Reset: waiting on sub-warp 3 for an instruction
        tick(); tick();
        check("post-reset", 2'd3, 1'b0, 1'b1);
        reset = 0;

        // Waits until there is both a valid fetch and a ready warp
        drive(0, 1, 0); tick();
        check("hold, fetch_valid = 0", 2'd3, 1'b0, 1'b1);
        drive(1, 0, 0); tick();
        check("hold, have_ready = 0", 2'd3, 1'b0, 1'b1);

        drive(1, 1, 0); tick();
        check("fetch_valid and have_ready => sub-warp 0", 2'd0, 1'b1, 1'b0);
        drive(0, 0, 0);

        // All four sub-warps active: 0 -> 3, regardless of fetch_valid/have_ready
        tick(); check("sub-warp 1", 2'd1, 1'b1, 1'b0);
        tick(); check("sub-warp 2", 2'd2, 1'b1, 1'b0);
        tick(); check("sub-warp 3 is last", 2'd3, 1'b1, 1'b1);

        // Back-to-back: the next instruction starts straight after the last sub-warp
        drive(1, 1, 0); tick();
        check("next instruction starts with no dead cycle", 2'd0, 1'b1, 1'b0);
        drive(0, 0, 0);
        tick(); check("sub-warp 1", 2'd1, 1'b1, 1'b0);
        tick(); check("sub-warp 2", 2'd2, 1'b1, 1'b0);
        tick(); check("sub-warp 3", 2'd3, 1'b1, 1'b1);

        for (int k = 0; k < 3; k++) begin
            tick();
            check("waiting while nothing is ready", 2'd3, 1'b0, 1'b1);
        end

        // Empty sub-warps are skipped; sub-warp 0 always issues
        next_mask = 32'h00FF_0000; // only sub-warp 2 active
        drive(1, 1, 0); tick();
        check("only sw2 active: sub-warp 0 still issues", 2'd0, 1'b1, 1'b0);
        drive(0, 0, 0);
        tick(); check("skips sub-warp 1, sub-warp 2 is last", 2'd2, 1'b1, 1'b1);
        tick(); check("waits on sub-warp 2", 2'd2, 1'b0, 1'b1);

        next_mask = 32'h0000_00FF; // only sub-warp 0 active
        drive(1, 1, 0); tick();
        check("only sw0 active: sub-warp 0", 2'd0, 1'b1, 1'b0);
        drive(0, 0, 0);
        tick(); check("minimum of 2 issue cycles: sub-warp 1 is last", 2'd1, 1'b1, 1'b1);
        tick(); check("waits on sub-warp 1", 2'd1, 1'b0, 1'b1);

        next_mask = 32'hFF00_FF00; // sub-warps 1 and 3 active
        drive(1, 1, 0); tick();
        check("sw1 and sw3 active: sub-warp 0", 2'd0, 1'b1, 1'b0);
        drive(0, 0, 0);
        tick(); check("sub-warp 1", 2'd1, 1'b1, 1'b0);
        tick(); check("skips sub-warp 2, sub-warp 3 is last", 2'd3, 1'b1, 1'b1);
        tick(); check("waits on sub-warp 3", 2'd3, 1'b0, 1'b1);

        // buffer_full mid-instruction: freeze at sub-warp 1, invalid, then resume at 2
        next_mask = ALL;
        drive(1, 1, 0); tick();
        check("sub-warp 0", 2'd0, 1'b1, 1'b0);
        drive(0, 0, 0); tick();
        check("sub-warp 1 before buffer_full", 2'd1, 1'b1, 1'b0);
        drive(0, 0, 1);
        #1;
        check("buffer_full makes the current sub-warp invalid immediately", 2'd1, 1'b0, 1'b0);
        for (int k = 0; k < 4; k++) begin
            tick();
            check("held at sub-warp 1 (buffer_full)", 2'd1, 1'b0, 1'b0);
        end
        drive(0, 0, 0);
        #1;
        check("buffer_full clears, sub-warp 1 valid again", 2'd1, 1'b1, 1'b0);
        tick();
        check("resumes at sub-warp 2 (not restarted)", 2'd2, 1'b1, 1'b0);
        tick();
        check("sub-warp 3", 2'd3, 1'b1, 1'b1);

        // buffer_full on the last sub-warp
        drive(1, 1, 1);
        tick();
        check("buffer_full at sub-warp 3 holds it", 2'd3, 1'b0, 1'b1);
        tick();
        check("still held", 2'd3, 1'b0, 1'b1);
        drive(1, 1, 0);
        #1;
        check("buffer_full clears, sub-warp 3 valid again", 2'd3, 1'b1, 1'b1);
        tick();
        check("next instruction starts", 2'd0, 1'b1, 1'b0);

        // buffer_full while waiting blocks the restart even if an instruction is ready
        drive(0, 0, 0);
        tick(); tick(); tick(); tick();
        check("waiting on sub-warp 3", 2'd3, 1'b0, 1'b1);
        drive(1, 1, 1);
        tick();
        check("buffer_full blocks the restart", 2'd3, 1'b0, 1'b1);
        tick();
        check("still blocked", 2'd3, 1'b0, 1'b1);
        drive(1, 1, 0);
        tick();
        check("buffer_full clears => sub-warp 0", 2'd0, 1'b1, 1'b0);

        // Mid-instruction reset
        drive(0, 0, 0);
        tick();
        check("sub-warp 1", 2'd1, 1'b1, 1'b0);
        reset = 1;
        tick();
        check("mid-instruction reset back to waiting", 2'd3, 1'b0, 1'b1);
        reset = 0;
        tick();
        check("stays waiting after reset", 2'd3, 1'b0, 1'b1);

        if (errors == 0) $display("ALL TESTS PASSED");
        else $fatal(1, "%0d TEST(S) FAILED", errors);

        $finish;
    end
endmodule
