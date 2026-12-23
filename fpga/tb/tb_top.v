`timescale 1ns/1ps
// Top-level testbench for the iCE40 sonar timer. Run from fpga/: see fpga/Makefile (sim).
// Schedule: one CS fall (= one SPI read) every 20 ms, like the ESP32 control tick. Tick n pings sensor n % 3
// with job n; that sensor's result is checked in the frame read at tick n + 2 (40 ms later, after the 30 ms
// timeout) and before its next ping at tick n + 3.
module tb_top;
    localparam NORMAL = 0, NO_ECHO = 1, GLITCH = 2, GLITCH_ONLY = 3, STUCK = 4;
    localparam real TICK_NS = 20_000_000.0;
    localparam real SCK_HALF_NS = 125.0;  // 4 MHz
    localparam NJOBS = 36;

    reg clk = 1'b0;
    always #41.6667 clk = ~clk;  // 12 MHz

    reg  sck = 1'b0, cs_n = 1'bx;
    // The pull-up raises CS at configuration. spi_frame clears bit_cnt only on a CS rising edge (hardware:
    // iCE40 FFs power up 0), so without this X->1 edge the first read would shift out X in simulation.
    initial #1 cs_n = 1'b1;
    wire miso;
    wire [2:0] trig, echo;

    top dut (.clk_12m(clk), .fpga_sck(sck), .fpga_cs_n(cs_n), .fpga_miso(miso),
             .sonar_l_trig(trig[0]), .sonar_l_echo(echo[0]),
             .sonar_f_trig(trig[1]), .sonar_f_echo(echo[1]),
             .sonar_r_trig(trig[2]), .sonar_r_echo(echo[2]));

    hcsr04_model m_l (.trig(trig[0]), .echo(echo[0]));
    hcsr04_model m_f (.trig(trig[1]), .echo(echo[1]));
    hcsr04_model m_r (.trig(trig[2]), .echo(echo[2]));

    // ---- failure bookkeeping -------------------------------------------------------------------------
    integer fails = 0, group_fails;
    task fail(input [8*120-1:0] msg);
        begin
            $display("TB FAIL: %0s (t=%0t ns)", msg, $time);
            fails = fails + 1;
            group_fails = group_fails + 1;
        end
    endtask
    task group_end(input [8*80-1:0] name);
        begin
            if (group_fails == 0) $display("PASS %0s", name);
            group_fails = 0;
        end
    endtask

    // ---- RTL-independent CRC-8/SMBUS reference (byte-wise, MSB first) --------------------------------
    function [7:0] crc_ref(input [71:0] d);
        integer b, j;
        reg [7:0] c;
        begin
            c = 8'h00;
            for (b = 0; b < 9; b = b + 1) begin
                c = c ^ d[71 - 8*b -: 8];
                for (j = 0; j < 8; j = j + 1) c = c[7] ? ((c << 1) ^ 8'h07) : (c << 1);
            end
            crc_ref = c;
        end
    endfunction

    // ---- SPI master: mode 0, 4 MHz, CS setup 500 ns, 80 bits sampled on rising SCK ----------------------
    task spi_read(output [79:0] f);
        integer i;
        begin
            cs_n = 1'b0;
            #500;
            for (i = 79; i >= 0; i = i - 1) begin
                #(SCK_HALF_NS);
                sck = 1'b1; f[i] = miso;
                #(SCK_HALF_NS);
                sck = 1'b0;
            end
            #(SCK_HALF_NS);
            cs_n = 1'b1;
        end
    endtask

    // ---- frame decode + per-read checks -----------------------------------------------------------------
    reg [79:0] frame;
    reg [15:0] res [0:2];
    reg [7:0]  seq [0:2];
    integer crc_bad = 0;
    task decode;
        begin
            {res[0], seq[0], res[1], seq[1], res[2], seq[2]} = frame[79:8];
            if (^frame === 1'bx || crc_ref(frame[79:8]) !== frame[7:0]) begin
                crc_bad = crc_bad + 1;
                $display("TB FAIL: frame %h CRC %h, reference %h", frame, frame[7:0], crc_ref(frame[79:8]));
                fails = fails + 1;
            end
        end
    endtask

    // ---- (a) CRC vectors through the RTL crc8 module --------------------------------------------------
    reg  [71:0] crc_in = 72'd0;
    wire [7:0]  crc_out;
    crc8 u_crc_check (.data(crc_in), .crc(crc_out));

    task test_crc_vectors;
        integer fd, n, nvec;
        reg [8*200-1:0] line;
        reg [71:0] p;
        reg [7:0]  c;
        begin
            nvec = 0;
            fd = $fopen("tb/crc_vectors.txt", "r");
            if (fd == 0) fail("cannot open tb/crc_vectors.txt (run from fpga/)");
            else begin
                while (!$feof(fd)) begin
                    line = 0;
                    n = $fgets(line, fd);
                    if (n > 0 && line[8*n-1 -: 8] != "#" && $sscanf(line, "%h %h", p, c) == 2) begin
                        crc_in = p;
                        #1;
                        nvec = nvec + 1;
                        if (crc_out !== c || crc_ref(p) !== c) begin
                            $display("TB FAIL: CRC vector %h: file %h, RTL %h, tb reference %h", p, c, crc_out, crc_ref(p));
                            fails = fails + 1; group_fails = group_fails + 1;
                        end
                    end
                end
                $fclose(fd);
                if (nvec < 8) fail("tb/crc_vectors.txt has fewer than 8 vectors");
            end
            $display("  %0d CRC vectors checked", nvec);
            group_end("a. CRC vectors (RTL crc8 vs file vs tb reference)");
        end
    endtask

    // ---- job table ------------------------------------------------------------------------------------
    integer job_mode [0:NJOBS-1];
    real    job_dist [0:NJOBS-1];
    integer job_glitch [0:NJOBS-1];
    real    dists [0:7];
    integer exp_seq [0:2];
    integer trig_before [0:2];
    integer i, n, s, k, cnt_err [0:4], cnt_ok [0:4];
    real    w, t0;

    task set_model(input integer s, input integer j);
        case (s)
            0: begin m_l.mode = job_mode[j]; m_l.dist_m = job_dist[j]; m_l.n_glitch = job_glitch[j]; end
            1: begin m_f.mode = job_mode[j]; m_f.dist_m = job_dist[j]; m_f.n_glitch = job_glitch[j]; end
            2: begin m_r.mode = job_mode[j]; m_r.dist_m = job_dist[j]; m_r.n_glitch = job_glitch[j]; end
        endcase
    endtask

    function integer trig_count(input integer s);
        trig_count = (s == 0) ? m_l.trig_count : (s == 1) ? m_f.trig_count : m_r.trig_count;
    endfunction
    function real trig_width(input integer s);
        trig_width = (s == 0) ? m_l.trig_width_us : (s == 1) ? m_f.trig_width_us : m_r.trig_width_us;
    endfunction
    function real echo_width(input integer s);
        echo_width = (s == 0) ? m_l.echo_width_us : (s == 1) ? m_f.echo_width_us : m_r.echo_width_us;
    endfunction

    // Check the result of job j (sensor j % 3) in the frame just read.
    task check_job(input integer j);
        integer s, m, r;
        begin
            s = j % 3; m = job_mode[j]; r = res[s];
            exp_seq[s] = (exp_seq[s] + 1) % 256;
            if (seq[s] !== exp_seq[s]) begin
                $display("TB FAIL: job %0d sensor %0d seq %0d, expected %0d", j, s, seq[s], exp_seq[s]);
                cnt_err[m] = cnt_err[m] + 1;
            end
            if (m == NORMAL || m == GLITCH) begin
                w = echo_width(s);
                if (r - w > 1.0 || w - r > 1.0) begin
                    $display("TB FAIL: job %0d sensor %0d d=%0.2f m: echo_us %0d, model pulse %0.3f us", j, s, job_dist[j], r, w);
                    cnt_err[m] = cnt_err[m] + 1;
                end else begin
                    if (m == NORMAL) $display("  sensor %0d d=%0.2f m: echo_us %0d, model %0.3f us, seq %0d", s, job_dist[j], r, w, seq[s]);
                    cnt_ok[m] = cnt_ok[m] + 1;
                end
            end else begin
                if (r !== ((m == STUCK) ? 16'hFFFE : 16'hFFFF)) begin
                    $display("TB FAIL: job %0d sensor %0d mode %0d: echo_us %h", j, s, m, r);
                    cnt_err[m] = cnt_err[m] + 1;
                end else cnt_ok[m] = cnt_ok[m] + 1;
            end
        end
    endtask

    integer rr_err = 0;
    initial begin
        group_fails = 0;
        test_crc_vectors;

        // jobs 0..23: range sweep, every distance on all three sensors
        dists[0] = 0.02; dists[1] = 0.05; dists[2] = 0.1; dists[3] = 0.5;
        dists[4] = 1.0;  dists[5] = 2.0;  dists[6] = 3.0; dists[7] = 4.0;
        for (i = 0; i < NJOBS; i = i + 1) begin job_mode[i] = NORMAL; job_dist[i] = 1.0; job_glitch[i] = 1; end
        for (i = 0; i < 24; i = i + 1) job_dist[i] = dists[i / 3];
        for (i = 24; i < 27; i = i + 1) job_mode[i] = NO_ECHO;               // L, F, R timeouts
        job_mode[27] = GLITCH;      job_dist[27] = 0.5;                       // L: glitch then real echo
        job_mode[28] = GLITCH_ONLY;                                           // F: only a glitch
        job_mode[29] = STUCK;                                                 // R: echo never falls
        job_mode[30] = GLITCH;      job_dist[30] = 0.02; job_glitch[30] = 3;  // L: 3 glitches then 2 cm echo
        job_mode[31] = STUCK;                                                 // F
        job_mode[32] = GLITCH_ONLY; job_glitch[32] = 3;                       // R
        // jobs 33..35: normal 1 m again, proves each sensor recovers after a fault
        for (i = 0; i < 3; i = i + 1) begin exp_seq[i] = 0; end
        for (i = 0; i < 5; i = i + 1) begin cnt_err[i] = 0; cnt_ok[i] = 0; end

        #2000;  // past the 16-clock POR
        // ticks 0 .. NJOBS+1
        for (n = 0; n < NJOBS + 2; n = n + 1) begin
            t0 = $realtime;
            s = n % 3;
            if (n < NJOBS) set_model(s, n);
            for (k = 0; k < 3; k = k + 1) trig_before[k] = trig_count(k);
            spi_read(frame);
            decode;
            if (n == 0) begin
                // (g) reset frame, read before any ping
                if (frame !== {16'hFFFF, 8'h00, 16'hFFFF, 8'h00, 16'hFFFF, 8'h00, 8'hBE})
                    fail("reset frame is not FFFF00 x3 + BE");
                $display("  reset frame %h", frame);
                group_end("g. reset frame (FFFF, seq 0, CRC BE)");
            end
            // (b) this CS fall must have pinged exactly sensor n % 3 with a ~12 us trigger
            for (k = 0; k < 3; k = k + 1)
                if (trig_count(k) - trig_before[k] != (k == s ? 1 : 0)) begin
                    $display("TB FAIL: tick %0d pinged sensor %0d (expected only %0d)", n, k, s);
                    rr_err = rr_err + 1;
                end
            w = trig_width(s);
            if (w < 11.9 || w > 12.1) begin
                $display("TB FAIL: tick %0d sensor %0d trigger %0.3f us (expected 12)", n, s, w);
                rr_err = rr_err + 1;
            end
            if (n >= 2) check_job(n - 2);
            #(t0 + TICK_NS - $realtime);
        end

        group_fails = rr_err;
        if (rr_err == 0) $display("  %0d CS falls pinged L,F,R,L,... with %0.3f us triggers", NJOBS + 2, trig_width(0));
        fails = fails + rr_err;
        group_end("b. round-robin L->F->R->L, trigger 12 us");
        group_fails = cnt_err[NORMAL]; fails = fails + cnt_err[NORMAL];
        group_end("c. range sweep 0.02..4 m on L/F/R (+-1 us, seq +1)");
        group_fails = cnt_err[NO_ECHO]; fails = fails + cnt_err[NO_ECHO];
        group_end("d. timeout, no echo -> FFFF");
        group_fails = cnt_err[GLITCH] + cnt_err[GLITCH_ONLY]; fails = fails + group_fails;
        group_end("e. glitch reject (50 us glitches -> real width; glitch only -> FFFF)");
        group_fails = cnt_err[STUCK]; fails = fails + cnt_err[STUCK];
        group_end("f. echo never falls -> FFFE");
        group_fails = crc_bad + m_l.errors + m_f.errors + m_r.errors;
        group_end("SPI readback CRC on every frame, model trigger checks");
        if (cnt_ok[NORMAL] != 27 || cnt_ok[NO_ECHO] != 3 || cnt_ok[GLITCH] != 2 || cnt_ok[GLITCH_ONLY] != 2 || cnt_ok[STUCK] != 2)
            fail("not every job was checked");

        fails = fails + m_l.errors + m_f.errors + m_r.errors;
        if (fails != 0) begin
            $display("TB FAIL: %0d failure(s)", fails);
            $fatal(1);
        end
        $display("TB PASS");
        $finish;
    end
endmodule
