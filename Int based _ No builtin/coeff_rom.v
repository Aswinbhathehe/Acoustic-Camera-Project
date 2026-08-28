module coeff_rom (
    input wire clk,
    input wire [10:0] angle_idx, // 0 to 1680 (1681 angles)
    output reg [1535:0] coeffs_out // 96 mics * 16 bits
);

    // BRAM inference for 1681 words, each 1536 bits wide
    reg [1535:0] rom [0:1680];

    initial begin
        // Loads the hex file exported from MATLAB
        $readmemh("coeffs_rom.mem", rom);
    end

    // Synchronous Read
    always @(posedge clk) begin
        coeffs_out <= rom[angle_idx];
    end

endmodule
