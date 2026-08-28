module beamformer_controller #(
    parameter NUM_MICS = 96,
    parameter DATA_WIDTH = 16,
    parameter NUM_ANGLES = 1681,
    parameter FRAME_LEN = 4410
)(
    input wire clk,
    input wire reset,
    
    // Audio I2S/Input Interface
    input wire audio_sample_valid,
    input wire signed [DATA_WIDTH-1:0] audio_in [0:NUM_MICS-1],
    
    // Controller Outputs
    output reg signed [63:0] best_beam_energy,
    output reg [10:0] best_angle_idx,
    output reg scan_complete
);

    // --- State Machine & Angle Counter ---
    reg [10:0] angle_cnt;
    reg processing;
    reg [12:0] frame_sample_cnt; // Counts up to FRAME_LEN (4410)
    
    // --- ROM Connection ---
    wire [1535:0] rom_data;
    
    coeff_rom rom_inst (
        .clk(clk),
        .angle_idx(angle_cnt),
        .coeffs_out(rom_data)
    );
    
    // Unpack ROM data into arrays for das_beamformer
    wire [5:0] d_int_arr [0:NUM_MICS-1];
    wire [8:0] w_frac_arr [0:NUM_MICS-1];
    
    genvar i;
    generate
        for (i = 0; i < NUM_MICS; i = i + 1) begin : unpack
            // Big endian mapping from the hex string representation
            assign d_int_arr[i]  = rom_data[(NUM_MICS-1-i)*16 + 10 +: 6];
            assign w_frac_arr[i] = rom_data[(NUM_MICS-1-i)*16 +: 9];
        end
    endgenerate
    
    // --- Beamformer Datapath ---
    wire signed [31:0] beam_sample;
    wire beam_valid;
    
    das_beamformer #(
        .NUM_MICS(NUM_MICS),
        .DATA_WIDTH(DATA_WIDTH)
    ) das_inst (
        .clk(clk),
        .reset(reset),
        .audio_valid(processing), 
        .audio_in(audio_in),
        .d_int(d_int_arr),
        .w_frac(w_frac_arr),
        .beam_out(beam_sample),
        .beam_valid(beam_valid)
    );
    
    // --- Energy Accumulator BRAM ---
    // Stores the integrated energy for each of the 1681 angles over FRAME_LEN samples
    reg signed [63:0] energy_bram [0:NUM_ANGLES-1];
    wire signed [63:0] sample_power = $signed(beam_sample) * $signed(beam_sample);
    
    // Pipelined delay matching for angle_cnt to align with beam_valid
    reg [10:0] angle_cnt_pipe [0:3]; 
    
    always @(posedge clk) begin
        if (reset) begin
            angle_cnt <= 0;
            processing <= 0;
            frame_sample_cnt <= 0;
            best_beam_energy <= 0;
            best_angle_idx <= 0;
            scan_complete <= 0;
        end else begin
            // Shift pipeline
            angle_cnt_pipe[0] <= angle_cnt;
            angle_cnt_pipe[1] <= angle_cnt_pipe[0];
            angle_cnt_pipe[2] <= angle_cnt_pipe[1];
            angle_cnt_pipe[3] <= angle_cnt_pipe[2];
            
            // Trigger scan when new audio sample arrives
            if (audio_sample_valid) begin
                processing <= 1;
                angle_cnt <= 0;
                scan_complete <= 0;
                
                // Track frame progression
                if (frame_sample_cnt < FRAME_LEN - 1) begin
                    frame_sample_cnt <= frame_sample_cnt + 1;
                end else begin
                    frame_sample_cnt <= 0;
                    best_beam_energy <= 0; // Reset peak detector for new frame
                end
            end else if (processing) begin
                if (angle_cnt < NUM_ANGLES - 1) begin
                    angle_cnt <= angle_cnt + 1;
                end else begin
                    processing <= 0;
                end
            end
            
            // Energy Accumulation & Peak Detection at pipeline output
            if (beam_valid) begin
                reg signed [63:0] current_accum;
                
                // If it's the first sample of a new frame, overwrite. Else, accumulate.
                if (frame_sample_cnt == 0) begin
                    current_accum = sample_power;
                end else begin
                    current_accum = energy_bram[angle_cnt_pipe[3]] + sample_power;
                end
                
                // Write back to BRAM
                energy_bram[angle_cnt_pipe[3]] <= current_accum;
                
                // At the end of the frame, perform peak detection
                if (frame_sample_cnt == FRAME_LEN - 1) begin
                    if (current_accum > best_beam_energy) begin
                        best_beam_energy <= current_accum;
                        best_angle_idx <= angle_cnt_pipe[3];
                    end
                    
                    // Fire scan_complete flag when the last angle of the frame is processed
                    if (angle_cnt_pipe[3] == NUM_ANGLES - 1) begin
                        scan_complete <= 1;
                    end
                end
            end else begin
                scan_complete <= 0;
            end
        end
    end

endmodule
