`default_nettype none
// One HC-SR04: trigger on `start`, time the echo in µs, post result + seq.
module sonar_timer #(
    parameter CLK_HZ     = 12000000,
    parameter PRESCALE   = CLK_HZ / 1000000,  // clocks per µs
    parameter TRIG_CLKS  = 12 * PRESCALE,     // 12 µs: margin over the 10 µs minimum at -50 ppm
    parameter MIN_US     = 100,               // below the 117 µs (2 cm) minimum echo
    parameter TIMEOUT_US = 30000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,   // one-clock pulse; restarts a running measurement
    input  wire        echo,    // asynchronous
    output reg         trig,
    output reg  [15:0] result,
    output reg  [7:0]  seq
);
    reg [1:0]  echo_sync;
    reg        echo_d;
    wire       echo_s = echo_sync[1];

    reg        busy;
    reg        counting;  // only a rising edge seen during this measurement starts a width count
    reg [7:0]  trig_cnt;
    reg [7:0]  pre;
    reg [15:0] elapsed_us;
    reg [15:0] width_us;
    wire       tick = (pre == PRESCALE - 1);

    always @(posedge clk) begin
        if (rst) begin
            echo_sync  <= 2'b00;
            echo_d     <= 1'b0;
            busy       <= 1'b0;
            counting   <= 1'b0;
            trig       <= 1'b0;
            trig_cnt   <= 8'd0;
            pre        <= 8'd0;
            elapsed_us <= 16'd0;
            width_us   <= 16'd0;
            result     <= 16'hFFFF;
            seq        <= 8'd0;
        end else begin
            echo_sync <= {echo_sync[0], echo};
            echo_d    <= echo_s;

            if (start) begin
                busy       <= 1'b1;
                counting   <= 1'b0;
                trig       <= 1'b1;
                trig_cnt   <= 8'd0;
                pre        <= 8'd0;
                elapsed_us <= 16'd0;
                width_us   <= 16'd0;
            end else if (busy) begin
                if (trig) begin
                    trig_cnt <= trig_cnt + 8'd1;
                    if (trig_cnt == TRIG_CLKS - 1) trig <= 1'b0;
                end

                pre <= tick ? 8'd0 : pre + 8'd1;
                if (tick) elapsed_us <= elapsed_us + 16'd1;

                if (echo_s && !echo_d) begin
                    counting <= 1'b1;
                    width_us <= 16'd0;
                end else if (counting && echo_s && tick) begin
                    width_us <= width_us + 16'd1;  // can't overflow: width <= elapsed <= TIMEOUT_US
                end

                if (counting && !echo_s && echo_d) begin
                    counting <= 1'b0;
                    if (width_us >= MIN_US) begin
                        result <= width_us;
                        seq    <= seq + 8'd1;
                        busy   <= 1'b0;
                    end
                end else if (tick && elapsed_us == TIMEOUT_US - 1) begin
                    result <= echo_s ? 16'hFFFE : 16'hFFFF;
                    seq    <= seq + 8'd1;
                    busy   <= 1'b0;
                    trig   <= 1'b0;
                end
            end
        end
    end
endmodule
`default_nettype wire
