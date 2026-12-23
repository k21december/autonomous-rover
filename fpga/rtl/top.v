`default_nettype none
// iCE40UP5K sonar timer. Each FPGA_CS falling edge freezes the SPI frame and pings the next sonar (L, F, R).
module top (
    input  wire clk_12m,
    input  wire fpga_sck,
    input  wire fpga_cs_n,
    output wire fpga_miso,
    output wire sonar_l_trig,
    input  wire sonar_l_echo,
    output wire sonar_f_trig,
    input  wire sonar_f_echo,
    output wire sonar_r_trig,
    input  wire sonar_r_echo
);
    // No reset pin: hold reset for 16 clocks after configuration (iCE40 FFs power up 0).
    reg [4:0] por = 5'd0;
    wire rst = ~por[4];
    always @(posedge clk_12m) if (rst) por <= por + 5'd1;

    reg [2:0] cs_sync;  // [1:0] synchroniser, [2] previous value for the edge detect
    wire cs_n_s  = cs_sync[1];
    wire cs_fall = cs_sync[2] & ~cs_sync[1];
    always @(posedge clk_12m) begin
        if (rst) cs_sync <= 3'b111;  // CS idles high (pull-up)
        else     cs_sync <= {cs_sync[1:0], fpga_cs_n};
    end

    reg [1:0] idx;    // 0 = L, 1 = F, 2 = R
    reg [2:0] start;
    always @(posedge clk_12m) begin
        if (rst) begin
            idx   <= 2'd0;
            start <= 3'b000;
        end else begin
            start <= 3'b000;
            if (cs_fall) begin
                start[idx] <= 1'b1;
                idx <= (idx == 2'd2) ? 2'd0 : idx + 2'd1;
            end
        end
    end

    wire [15:0] res_l, res_f, res_r;
    wire [7:0]  seq_l, seq_f, seq_r;

    sonar_timer u_l (.clk(clk_12m), .rst(rst), .start(start[0]), .echo(sonar_l_echo),
                     .trig(sonar_l_trig), .result(res_l), .seq(seq_l));
    sonar_timer u_f (.clk(clk_12m), .rst(rst), .start(start[1]), .echo(sonar_f_echo),
                     .trig(sonar_f_trig), .result(res_f), .seq(seq_f));
    sonar_timer u_r (.clk(clk_12m), .rst(rst), .start(start[2]), .echo(sonar_r_echo),
                     .trig(sonar_r_trig), .result(res_r), .seq(seq_r));

    spi_frame u_spi (.clk(clk_12m), .cs_n_sync(cs_n_s),
                     .payload({res_l, seq_l, res_f, seq_f, res_r, seq_r}),
                     .sck(fpga_sck), .cs_n(fpga_cs_n), .miso(fpga_miso));
endmodule
`default_nettype wire
