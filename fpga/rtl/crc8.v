`default_nettype none
// CRC-8/SMBUS: poly 0x07, init 0, no reflection, no xorout. data[71:64] is frame byte 0.
module crc8 (
    input  wire [71:0] data,
    output reg  [7:0]  crc
);
    integer i;
    always @* begin
        crc = 8'h00;
        for (i = 71; i >= 0; i = i - 1)
            crc = {crc[6:0], 1'b0} ^ ((crc[7] ^ data[i]) ? 8'h07 : 8'h00);
    end
endmodule
`default_nettype wire
