module das_beamformer #(
    parameter NUM_MICS = 96,
    parameter DATA_WIDTH = 16
)(
    input wire clk,
    input wire reset,
    
    // Audio Input Interface (Simplified)
    input wire audio_valid,
    input wire signed [DATA_WIDTH-1:0] audio_in [0:NUM_MICS-1],
    
    // ROM Interface (Assuming coefficients are fed externally for this module)
    input wire [5:0] d_int [0:NUM_MICS-1],
    input wire [8:0] w_frac [0:NUM_MICS-1],
    
    // Beamformer Output
    output reg signed [31:0] beam_out,
    output reg beam_valid
);

    // Internal wires for interpolator outputs
    wire signed [DATA_WIDTH-1:0] x1 [0:NUM_MICS-1];
    wire signed [DATA_WIDTH-1:0] x2 [0:NUM_MICS-1];
    wire signed [DATA_WIDTH-1:0] y_interp [0:NUM_MICS-1];
    
    // Generate Delay Lines and Interpolators for all mics
    genvar i;
    generate
        for (i = 0; i < NUM_MICS; i = i + 1) begin : mic_channel
            delay_line #(
                .DATA_WIDTH(16),
                .DEPTH(64),
                .ADDR_WIDTH(6)
            ) delay_inst (
                .clk(clk),
                .reset(reset),
                .write_en(audio_valid),
                .data_in(audio_in[i]),
                .delay_int(d_int[i]),
                .data_out_x1(x1[i]),
                .data_out_x2(x2[i])
            );
            
            q8_interpolator #(
                .DATA_WIDTH(16)
            ) interp_inst (
                .clk(clk),
                .x1(x1[i]),
                .x2(x2[i]),
                .w_frac(w_frac[i]),
                .y_interp(y_interp[i])
            );
        end
    endgenerate

    // Pipelined Accumulation (Simplified Adder Tree)
    // In a production design, a 96-input adder tree needs multiple pipeline stages.
    // For demonstration, here is a simple synchronous accumulator.
    integer j;
    reg signed [31:0] sum_acc;
    
    // 3 clock cycles delay from delay_line (1) + interpolator (2)
    reg [2:0] valid_pipe;
    
    always @(posedge clk) begin
        if (reset) begin
            beam_out <= 0;
            beam_valid <= 0;
            valid_pipe <= 0;
        end else begin
            // Shift register to track valid data through pipeline
            valid_pipe <= {valid_pipe[1:0], audio_valid};
            
            if (valid_pipe[2]) begin
                sum_acc = 0;
                for (j = 0; j < NUM_MICS; j = j + 1) begin
                    sum_acc = sum_acc + y_interp[j];
                end
                beam_out <= sum_acc;
                beam_valid <= 1;
            end else begin
                beam_valid <= 0;
            end
        end
    end

endmodule
