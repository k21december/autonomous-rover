`timescale 1ns/1ps
// Behavioural HC-SR04. The testbench sets `mode`, `dist_m`, `n_glitch` hierarchically before the trigger.
// Measures every trigger pulse (error if < 10 µs). Echo starts ~0.5 ms after the trigger falls.
module hcsr04_model (
    input  wire trig,
    output reg  echo
);
    localparam NORMAL = 0, NO_ECHO = 1, GLITCH = 2, GLITCH_ONLY = 3, STUCK = 4;
    localparam real DELAY_NS = 500_000.0, GLITCH_NS = 50_000.0, GAP_NS = 150_000.0;
    localparam real STUCK_NS = 35_000_000.0;  // longer than the 30 ms timeout, ends before the next ping

    integer mode = NORMAL;
    real    dist_m = 1.0;
    integer n_glitch = 1;

    integer trig_count = 0;
    integer errors = 0;
    real    trig_width_us = 0.0;
    real    echo_width_us = 0.0;  // width of the last real echo actually driven

    real t_rise, t_echo;
    event fire;
    integer k;

    initial echo = 1'b0;

    reg armed = 1'b0;  // ignore the X->0 edge at power-up: only a 0/X->1->0 pulse counts
    always @(posedge trig) if (trig === 1'b1) begin t_rise = $realtime; armed = 1'b1; end
    always @(negedge trig) if (armed) begin
        armed = 1'b0;
        trig_width_us = ($realtime - t_rise) / 1000.0;
        trig_count = trig_count + 1;
        if (trig_width_us < 10.0) begin
            errors = errors + 1;
            $display("TB FAIL: %m trigger only %0.3f us (< 10 us)", trig_width_us);
        end else
            -> fire;
    end

    always @(fire) begin
        #(DELAY_NS);
        if (mode == GLITCH || mode == GLITCH_ONLY)
            for (k = 0; k < n_glitch; k = k + 1) begin
                echo = 1'b1; #(GLITCH_NS);
                echo = 1'b0; #(GAP_NS);
            end
        if (mode == NORMAL || mode == GLITCH) begin
            t_echo = $realtime;
            echo = 1'b1; #(2.0 * dist_m / 343.0 * 1e9);
            echo = 1'b0;
            echo_width_us = ($realtime - t_echo) / 1000.0;
        end else if (mode == STUCK) begin
            echo = 1'b1; #(STUCK_NS);
            echo = 1'b0;
        end
    end
endmodule
