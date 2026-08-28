module delay_line #(
    parameter DATA_WIDTH = 16,
    parameter DEPTH = 64, // Must be power of 2 for easy wrap-around
    parameter ADDR_WIDTH = 6
)(
    input wire clk,
    input wire reset,
    
    // Write port (Incoming Audio)
    input wire write_en,
    input wire signed [DATA_WIDTH-1:0] data_in,
    
    // Read port (Beamformer requesting delayed sample)
    input wire [ADDR_WIDTH-1:0] delay_int,
    output wire signed [DATA_WIDTH-1:0] data_out_x1,
    output wire signed [DATA_WIDTH-1:0] data_out_x2
);

    // BRAM or distributed RAM array
    reg signed [DATA_WIDTH-1:0] mem [0:DEPTH-1];
    
    // Write pointer
    reg [ADDR_WIDTH-1:0] write_ptr;
    
    always @(posedge clk) begin
        if (reset) begin
            write_ptr <= 0;
        end else if (write_en) begin
            mem[write_ptr] <= data_in;
            write_ptr <= write_ptr + 1; // Wraps around automatically if DEPTH is 2^ADDR_WIDTH
        end
    end
    
    // The MATLAB code advances the signal by delay_int, meaning we look back in time.
    // data_out_x1 is the sample at (write_ptr - delay_int)
    // data_out_x2 is the sample at (write_ptr - delay_int - 1)
    
    wire [ADDR_WIDTH-1:0] read_addr_x1 = write_ptr - delay_int;
    wire [ADDR_WIDTH-1:0] read_addr_x2 = write_ptr - delay_int - 1;
    
    // Synchronous read (1-cycle latency)
    reg signed [DATA_WIDTH-1:0] reg_data_out_x1;
    reg signed [DATA_WIDTH-1:0] reg_data_out_x2;
    
    always @(posedge clk) begin
        reg_data_out_x1 <= mem[read_addr_x1];
        reg_data_out_x2 <= mem[read_addr_x2];
    end
    
    assign data_out_x1 = reg_data_out_x1;
    assign data_out_x2 = reg_data_out_x2;

endmodule
