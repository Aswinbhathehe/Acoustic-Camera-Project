module q8_interpolator #(
    parameter DATA_WIDTH = 16
)(
    input wire clk,
    
    input wire signed [DATA_WIDTH-1:0] x1,
    input wire signed [DATA_WIDTH-1:0] x2,
    input wire [8:0] w_frac, // 9 bits to represent 0 to 256
    
    output reg signed [DATA_WIDTH-1:0] y_interp
);

    // MATLAB logic: y = ((256 - w)*x1 + w*x2) >> 8
    
    wire [8:0] w1 = 9'd256 - w_frac;
    wire [8:0] w2 = w_frac;
    
    // Multiplication results need to accommodate 16-bit signed * 9-bit unsigned
    // Result is 25 bits
    reg signed [25:0] mult_x1;
    reg signed [25:0] mult_x2;
    reg signed [25:0] sum;
    
    always @(posedge clk) begin
        // Pipeline Stage 1: Multiplication
        // Convert w1/w2 to signed for consistent signed multiplication
        mult_x1 <= x1 * $signed({1'b0, w1}); 
        mult_x2 <= x2 * $signed({1'b0, w2});
        
        // Pipeline Stage 2: Addition
        sum <= mult_x1 + mult_x2;
        
        // Pipeline Stage 3: Output Formatting
        // Right shift by 8 is slicing [23:8] assuming no overflow beyond 16 bits
        y_interp <= sum[23:8];
    end

endmodule
