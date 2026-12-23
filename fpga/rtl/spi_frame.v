`default_nettype none
// 80-bit frame {payload, crc}: follows the payload while synced CS is high, holds while low.
// Shift side runs on fpga_sck (mode 0, MSB first).
module spi_frame (
    input  wire        clk,
    input  wire        cs_n_sync,  // cs_n after the 2-flop synchroniser
    input  wire [71:0] payload,
    input  wire        sck,
    input  wire        cs_n,       // raw pin
    output wire        miso
);
    wire [7:0] crc;
    crc8 u_crc (.data(payload), .crc(crc));

    reg [79:0] frame;
    // No reset: cs_n_sync resets high, so the frame tracks the reset results (with a valid CRC).
    always @(posedge clk)
        if (cs_n_sync) frame <= {payload, crc};

    // Bit 0 is on MISO as soon as CS falls; the ESP32 samples on rising SCK, we advance on falling.
    reg [6:0] bit_cnt = 7'd0;  // iCE40 FFs power up at 0; also keeps sim free of X before the first CS edge
    always @(negedge sck or posedge cs_n) begin
        if (cs_n)              bit_cnt <= 7'd0;
        else if (bit_cnt < 80) bit_cnt <= bit_cnt + 7'd1;
    end

    assign miso = (bit_cnt < 80) ? frame[79 - bit_cnt] : 1'b0;
endmodule
`default_nettype wire
