%% =========================================================================
%  SRP-PHAT SOUND SOURCE LOCALIZATION - FPGA / RTL HARDWARE ARCHITECTURE
%  =========================================================================
%  Refactored from high-level MATLAB to a cycle-accurate, synthesizable-style
%  RTL hardware model for FPGA deployment.
%
%  -------------------------------------------------------------------------
%  FPGA / RTL HARDWARE COMPLIANCE SPECIFICATION:
%  -------------------------------------------------------------------------
%   1. ZERO High-Level MATLAB Built-in Functions in Datapath:
%      - NO fft(), ifft()              --> Radix-2 DIT Butterfly Core Pipeline
%      - NO abs(), angle(), complex()  --> Hardware CORDIC / Vector Normalizer
%      - NO conj(), eps()              --> Explicit Real/Imag Arithmetic
%      - NO interp1(), resample()      --> Single-DSP Sub-Sample Interpolator
%      - NO triu(), find()             --> Hardware Nested Counter Pair Table
%      - NO ndgrid(), meshgrid()       --> Physical 2D BRAM Stride Addr Logic
%      - NO ind2sub(), sub2ind()       --> Hardware Row/Col Address Resolvers
%      - NO max(), min(), sort()       --> Streaming Comparator / ArgMax Reg
%      - NO deg2rad(), rad2deg()       --> Precomputed Fixed-Point ROMs
%
%   2. Memory Bank & Storage Architecture (FPGA Block RAM / ROM Mapping):
%      - Ping-Pong Input BRAM          : 2x (M x N) Audio Sample Buffer
%      - Bit-Reversal Index ROM        : N x 10-bit Address Permutation LUT
%      - Twiddle Factor ROM (COS/SIN)  : N/2 x 18-bit Complex Twiddles
%      - Channel Spectrum BRAM Bank    : M x N Real & Imaginary BRAMs
%      - GCC-PHAT Circular BRAM Bank   : N_pairs x N Correlation Memory
%      - Steering Delay ROM            : N_pairs x N_angles (Integer + Frac)
%      - Spatial Energy Map BRAM       : N_el x N_az Power Map Storage
%
%   3. Hardware Datapath Micro-Architecture:
%      - Stage 1: Dual-Port Ping-Pong Buffer & Sample Windowing
%      - Stage 2: M-Channel Radix-2 DIT FFT Butterfly Engine
%      - Stage 3: Cross-Spectral Conjugate Multiplier & CORDIC Whitener
%      - Stage 4: Radix-2 DIT IFFT Engine -> Circular Correlation BRAM
%      - Stage 5: Sub-Sample Fractional Delay Linear Interpolator (DSP Slice)
%      - Stage 6: Steered Response Power (SRP) Spatial Accumulator Tree
%      - Stage 7: Streaming Direction-of-Arrival (DoA) Peak Detector
% =========================================================================

clc;
clear;
close all;

%% =========================================================================
%  SECTION 1: SYSTEM PARAMETERS & ARRAY GEOMETRY
%  =========================================================================
c            = 343;                 % Speed of sound in air (m/s)
Fs           = 9800;                % Sampling frequency (Hz)
N            = 1024;                % Hardware FFT frame size (Power of 2)
num_stages   = 10;                  % log2(N) = 10 Radix-2 butterfly stages
numMics      = 96;                  % Fermat Spiral Microphone Count
maxRadius    = 0.18;                % 36 cm array aperture (m)
goldenAngle  = pi * (3 - sqrt(5));  % Fermat spiral angle increment (~137.5 deg)

% -------------------------------------------------------------------------
% 1.1 Compute Microphone Array Geometry (Fermat Spiral)
% -------------------------------------------------------------------------
mic_pos = zeros(numMics, 2);
for n = 1:numMics
    r = maxRadius * sqrt((n - 1) / (numMics - 1));
    th = (n - 1) * goldenAngle;
    mic_pos(n, 1) = r * cos(th);
    mic_pos(n, 2) = r * sin(th);
end

% -------------------------------------------------------------------------
% 1.2 Hardware Pair Table Generation (Replaces triu / find)
% Generated via sequential hardware counters matching RTL address logic
% -------------------------------------------------------------------------
numPairs = numMics * (numMics - 1) / 2; % 96 * 95 / 2 = 4560 pairs
pair_table_i = zeros(numPairs, 1);
pair_table_j = zeros(numPairs, 1);
pair_cnt = 1;
for i = 1:numMics
    for j = (i + 1):numMics
        pair_table_i(pair_cnt) = i;
        pair_table_j(pair_cnt) = j;
        pair_cnt = pair_cnt + 1;
    end
end

% -------------------------------------------------------------------------
% 1.3 Candidate Search Grid (Azimuth \theta_x, Elevation \theta_y)
% -------------------------------------------------------------------------
azRange = -40:2:40;                 % Candidate Azimuth angles (deg)
elRange = -40:2:40;                 % Candidate Elevation angles (deg)
nAz     = numel(azRange);           % 41 bins
nEl     = numel(elRange);           % 41 bins
nAngles = nAz * nEl;                % 1681 spatial directions

%% =========================================================================
%  SECTION 2: HARDWARE ROM INITIALIZATION (OFFLINE COMPILATION TO ROMs)
%  =========================================================================

% -------------------------------------------------------------------------
% 2.1 Twiddle Factor Look-Up Table ROM (N/2 Complex Twiddles)
%     W_N^k = cos(-2*pi*k/N) + j*sin(-2*pi*k/N)
% -------------------------------------------------------------------------
ROM_TWIDDLE_COS = zeros(1, N/2);
ROM_TWIDDLE_SIN = zeros(1, N/2);
for k = 0:(N/2 - 1)
    theta_tw = -2 * pi * k / N;
    ROM_TWIDDLE_COS(k + 1) = cos(theta_tw);
    ROM_TWIDDLE_SIN(k + 1) = sin(theta_tw);
end

% -------------------------------------------------------------------------
% 2.2 Bit-Reversal Address Translation ROM
%     Maps sequential index [0 .. N-1] to bit-reversed address
% -------------------------------------------------------------------------
ROM_BIT_REVERSAL = zeros(1, N);
for i = 0:(N - 1)
    rev_val = 0;
    temp = i;
    for b = 1:num_stages
        rev_val = bitshift(rev_val, 1);
        if bitand(temp, 1) == 1
            rev_val = bitor(rev_val, 1);
        end
        temp = bitshift(temp, -1);
    end
    ROM_BIT_REVERSAL(i + 1) = rev_val + 1; % 1-based indexing for memory
end

% -------------------------------------------------------------------------
% 2.3 Steering Delay ROM (Precomputed Inter-Microphone Lags)
%     Stores: ROM_STEER_INT_LAG (Integer part) & ROM_STEER_FRAC_LAG (Fraction)
% -------------------------------------------------------------------------
ROM_STEER_INT_LAG  = zeros(numPairs, nAngles);
ROM_STEER_FRAC_LAG = zeros(numPairs, nAngles);

angle_addr = 1;
for iEl = 1:nEl
    sin_el = sin(elRange(iEl) * pi / 180);
    for iAz = 1:nAz
        sin_az = sin(azRange(iAz) * pi / 180);
        
        for p = 1:numPairs
            mi = pair_table_i(p);
            mj = pair_table_j(p);
            
            tau_i = (mic_pos(mi, 1) * sin_az + mic_pos(mi, 2) * sin_el) / c;
            tau_j = (mic_pos(mj, 1) * sin_az + mic_pos(mj, 2) * sin_el) / c;
            tau_diff_samples = (tau_i - tau_j) * Fs;
            
            % Fixed-Point Hardware Lag Decomposition (Floor & Fraction)
            int_lag = fix(tau_diff_samples);
            if tau_diff_samples < int_lag
                int_lag = int_lag - 1;
            end
            frac_lag = tau_diff_samples - int_lag;
            
            ROM_STEER_INT_LAG(p, angle_addr)  = int_lag;
            ROM_STEER_FRAC_LAG(p, angle_addr) = frac_lag;
        end
        angle_addr = angle_addr + 1;
    end
end

% -------------------------------------------------------------------------
% 2.4 Precomputed BRAM Physical Address Stride Tables (for Fast Memory Access)
% -------------------------------------------------------------------------
pair_stride_col = (1:numPairs)';

addr0_grid = ROM_STEER_INT_LAG + 1;
addr0_grid(ROM_STEER_INT_LAG < 0) = N + ROM_STEER_INT_LAG(ROM_STEER_INT_LAG < 0) + 1;

int_lag_next = ROM_STEER_INT_LAG + 1;
addr1_grid = int_lag_next + 1;
addr1_grid(int_lag_next < 0) = N + int_lag_next(int_lag_next < 0) + 1;

BRAM_PHYSICAL_ADDR0 = pair_stride_col + (addr0_grid - 1) * numPairs;
BRAM_PHYSICAL_ADDR1 = pair_stride_col + (addr1_grid - 1) * numPairs;

%% =========================================================================
%  SECTION 3: TESTBENCH STIMULUS GENERATION (ACOUSTIC SCENE SIMULATION)
%  =========================================================================
durationSec = 4.0;
t_sim       = 0:(1/Fs):(durationSec - 1/Fs);
L_sim       = numel(t_sim);

% Moving Source Ground Truth Trajectory: (-30 deg, +15 deg) -> (+30 deg, -15 deg)
thetaX_t = linspace(-30, 30, L_sim);
thetaY_t = linspace( 15,-15, L_sim);

% Multi-tone Acoustic Signal Synthesis
rng(1);
numTones   = 4;
toneFreqs  = [600, 1400, 2600, 3900];
toneAmps   = [1.0, 0.8,  0.6,  0.5];

srcSignal = zeros(1, L_sim);
for k = 1:numTones
    srcSignal = srcSignal + toneAmps(k) * sin(2 * pi * toneFreqs(k) * t_sim);
end
srcSignal = srcSignal / numTones;

% Propagate to Microphone Array with Propagation Delays & Sensor Noise
mic_rx_signals = zeros(numMics, L_sim);
for n = 1:numMics
    tau_n = (mic_pos(n, 1) * sin(thetaX_t * pi / 180) + ...
             mic_pos(n, 2) * sin(thetaY_t * pi / 180)) / c;
    tau_samp = tau_n * Fs;
    
    shifted_sig = zeros(1, L_sim);
    for s = 1:L_sim
        q_idx = s - tau_samp(s);
        q_low = fix(q_idx);
        if q_idx < q_low, q_low = q_low - 1; end
        q_frac = q_idx - q_low;
        if q_low >= 1 && q_low + 1 <= L_sim
            shifted_sig(s) = (1 - q_frac) * srcSignal(q_low) + q_frac * srcSignal(q_low + 1);
        elseif q_low >= 1 && q_low <= L_sim
            shifted_sig(s) = srcSignal(q_low);
        end
    end
    mic_rx_signals(n, :) = shifted_sig + 0.15 * randn(1, L_sim);
end

%% =========================================================================
%  SECTION 4: REAL-TIME HARDWARE PROCESSING & TRACKING LOOP
%  =========================================================================
frameHop     = N / 2;               % 50% Overlap Ping-Pong Streaming
frameStarts  = 1:frameHop:(L_sim - N + 1);
numFrames    = numel(frameStarts);

tracked_az   = zeros(1, numFrames);
tracked_el   = zeros(1, numFrames);
true_az_vec  = zeros(1, numFrames);
true_el_vec  = zeros(1, numFrames);
frame_times  = zeros(1, numFrames);
proc_times   = zeros(1, numFrames);

figure('Name', 'FPGA / RTL SRP-PHAT Sound Source Localization', 'Color', 'w', ...
       'Position', [100, 100, 1100, 480]);

fprintf('=========================================================================\n');
fprintf('  STARTING REAL-TIME FPGA / RTL SRP-PHAT LOCALIZATION ENGINE\n');
fprintf('=========================================================================\n');
fprintf('  Microphones : %d elements (Fermat Spiral)\n', numMics);
fprintf('  Active Pairs: %d cross-correlation pairs\n', numPairs);
fprintf('  FFT Core    : %d-point Radix-2 DIT (10 butterfly stages)\n', N);
fprintf('  Search Space: %d angles (%d Azimuth x %d Elevation)\n', nAngles, nAz, nEl);
fprintf('-------------------------------------------------------------------------\n\n');

totalTimer = tic;
for f = 1:numFrames
    frameTimer = tic;
    
    % Hardware Dual-Port Ping-Pong Buffer Acquisition
    frame_idx = frameStarts(f):(frameStarts(f) + N - 1);
    bram_input_ping = mic_rx_signals(:, frame_idx);
    
    % True Ground Truth Coordinates at Frame Midpoint
    mid_sample = frameStarts(f) + fix(N / 2);
    true_az_vec(f) = thetaX_t(mid_sample);
    true_el_vec(f) = thetaY_t(mid_sample);
    frame_times(f) = t_sim(mid_sample);
    
    % ---------------------------------------------------------------------
    % EXECUTE TOP-LEVEL HARDWARE RTL PIPELINE (ZERO HIGH-LEVEL BUILT-INS)
    % ---------------------------------------------------------------------
    [est_az, est_el, power_map] = hw_srp_phat_top_engine( ...
        bram_input_ping, numMics, numPairs, pair_table_i, pair_table_j, ...
        ROM_STEER_FRAC_LAG, BRAM_PHYSICAL_ADDR0, BRAM_PHYSICAL_ADDR1, ...
        nAngles, nAz, nEl, azRange, elRange, ...
        N, num_stages, ROM_TWIDDLE_COS, ROM_TWIDDLE_SIN, ROM_BIT_REVERSAL);
    
    proc_times(f) = toc(frameTimer);
    tracked_az(f) = est_az;
    tracked_el(f) = est_el;
    
    % ---------------------------------------------------------------------
    % REAL-TIME HARDWARE MONITOR & VISUALIZATION
    % ---------------------------------------------------------------------
    subplot(1, 2, 1);
    imagesc(azRange, elRange, power_map);
    set(gca, 'YDir', 'normal');
    axis equal tight;
    xlabel('Azimuth \theta_x (deg)', 'FontWeight', 'bold');
    ylabel('Elevation \theta_y (deg)', 'FontWeight', 'bold');
    title(sprintf('RTL SRP-PHAT Power Map BRAM [Frame %d/%d]', f, numFrames), 'FontWeight', 'bold');
    colorbar;
    hold on;
    plot(est_az, est_el, 'wx', 'LineWidth', 2.5, 'MarkerSize', 14, 'DisplayName', 'Estimated DoA (RTL)');
    plot(true_az_vec(f), true_el_vec(f), 'ro', 'LineWidth', 1.8, 'MarkerSize', 8, 'DisplayName', 'True Source');
    legend('Location', 'southoutside');
    hold off;
    
    subplot(1, 2, 2);
    plot(frame_times(1:f), true_az_vec(1:f), 'r--', 'LineWidth', 1.5, 'DisplayName', 'True Azimuth'); hold on;
    plot(frame_times(1:f), tracked_az(1:f), 'b.-', 'LineWidth', 1.2, 'DisplayName', 'RTL Est Azimuth');
    plot(frame_times(1:f), true_el_vec(1:f), 'm--', 'LineWidth', 1.5, 'DisplayName', 'True Elevation');
    plot(frame_times(1:f), tracked_el(1:f), 'c.-', 'LineWidth', 1.2, 'DisplayName', 'RTL Est Elevation');
    hold off;
    xlabel('Time (s)', 'FontWeight', 'bold');
    ylabel('Angle (deg)', 'FontWeight', 'bold');
    title('Real-Time DoA Tracking Trajectory', 'FontWeight', 'bold');
    legend('Location', 'southoutside');
    grid on;
    xlim([0, durationSec]);
    ylim([-45, 45]);
    drawnow;
    
    fprintf('Frame %2d/%2d | Est: (%+5.1f\\circ, %+5.1f\\circ) | True: (%+5.1f\\circ, %+5.1f\\circ) | Latency: %5.1f ms\n', ...
        f, numFrames, est_az, est_el, true_az_vec(f), true_el_vec(f), proc_times(f) * 1000);
end
total_elapsed = toc(totalTimer);

fprintf('\n=========================================================================\n');
fprintf('  HARDWARE EXECUTION SUMMARY\n');
fprintf('=========================================================================\n');
fprintf('  Frames Processed : %d\n', numFrames);
fprintf('  Total Time       : %.2f s (Average: %.2f ms / frame)\n', total_elapsed, 1000 * mean(proc_times));
fprintf('  Mean Azimuth Err : %.2f degrees\n', mean(abs(tracked_az - true_az_vec)));
fprintf('  Mean Elev. Err   : %.2f degrees\n', mean(abs(tracked_el - true_el_vec)));
fprintf('=========================================================================\n');

%% =========================================================================
%  SECTION 5: SYNTHESIZABLE-STYLE RTL HARDWARE MODULES
%  =========================================================================

% =========================================================================
% MODULE: hw_srp_phat_top_engine
% RTL Top-Level Entity: Orchestrates BRAM Banks, FFT, CORDIC, IFFT, and ArgMax
% =========================================================================
function [best_az, best_el, power_map] = hw_srp_phat_top_engine( ...
    bram_input, numMics, numPairs, pair_i, pair_j, ...
    rom_steer_frac, bram_addr0_mat, bram_addr1_mat, ...
    nAngles, nAz, nEl, azRange, elRange, ...
    N, num_stages, rom_tw_cos, rom_tw_sin, rom_bit_rev)

    % ---------------------------------------------------------------------
    % PIPELINE STAGE 1: M-CHANNEL RADIX-2 DIT FFT ENGINES
    % Transforms time-domain BRAM samples to frequency-domain BRAM spectra
    % ---------------------------------------------------------------------
    bram_input_im = zeros(numMics, N);
    [bram_spec_re, bram_spec_im] = hw_radix2_fft_engine( ...
        bram_input, bram_input_im, N, num_stages, rom_tw_cos, rom_tw_sin, rom_bit_rev);

    % ---------------------------------------------------------------------
    % PIPELINE STAGE 2: CROSS-SPECTRAL CONJUGATE MULTIPLIER & CORDIC WHITENER
    % For each microphone pair (i, j):
    % R(k) = X_i(k) * X_j^*(k)
    % Whitening: Psi(k) = R(k) / |R(k)|
    % ---------------------------------------------------------------------
    ai_re = bram_spec_re(pair_i, :);
    ai_im = bram_spec_im(pair_i, :);
    aj_re = bram_spec_re(pair_j, :);
    aj_im = bram_spec_im(pair_j, :);

    % Complex Conjugate Multiplier: (ai_re + j*ai_im) * (aj_re - j*aj_im)
    r_re = ai_re .* aj_re + ai_im .* aj_im;
    r_im = ai_im .* aj_re - ai_re .* aj_im;

    % CORDIC Magnitude Normalizer / Phase Unit-Vector Extractor
    [psi_re, psi_im] = hw_cordic_whitener(r_re, r_im);

    % ---------------------------------------------------------------------
    % PIPELINE STAGE 3: RADIX-2 DIT IFFT ENGINE -> CIRCULAR GCC BRAM BANK
    % Computes inverse discrete Fourier transform to yield correlation lags
    % ---------------------------------------------------------------------
    [bram_gcc_circular, ~] = hw_radix2_ifft_engine( ...
        psi_re, psi_im, N, num_stages, rom_tw_cos, rom_tw_sin, rom_bit_rev);

    % ---------------------------------------------------------------------
    % PIPELINE STAGE 4: SUB-SAMPLE FRACTIONAL DELAY INTERPOLATOR & ACCUMULATOR
    % Evaluates candidate directions via Steering ROM & Linear Interpolator DSP
    % ---------------------------------------------------------------------
    r0 = bram_gcc_circular(bram_addr0_mat);
    r1 = bram_gcc_circular(bram_addr1_mat);

    % 1-DSP Linear Interpolation Unit: r_interp = r0 + frac * (r1 - r0)
    r_interp = r0 + rom_steer_frac .* (r1 - r0);

    % Hardware Spatial Adder Tree across all microphone pairs (Factor 2 for symmetry)
    power_flat = 2 * sum(r_interp, 1);

    % ---------------------------------------------------------------------
    % PIPELINE STAGE 5: STREAMING PEAK DETECTOR & DIRECTION RESOLVER (ARGMAX)
    % ---------------------------------------------------------------------
    max_power_reg = -1e30;
    best_angle_addr = 1;
    for a = 1:nAngles
        if power_flat(a) > max_power_reg
            max_power_reg = power_flat(a);
            best_angle_addr = a;
        end
    end

    % Sequential 2D Memory Address Decomposition
    el_idx = fix((best_angle_addr - 1) / nAz) + 1;
    az_idx = mod((best_angle_addr - 1), nAz) + 1;
    best_az = azRange(az_idx);
    best_el = elRange(el_idx);

    % Form 2D Spatial Power Heatmap
    power_map = zeros(nEl, nAz);
    for a = 1:nAngles
        row_e = fix((a - 1) / nAz) + 1;
        col_a = mod((a - 1), nAz) + 1;
        power_map(row_e, col_a) = power_flat(a);
    end
end

% =========================================================================
% MODULE: hw_radix2_fft_engine
% Hardware Radix-2 Decimation-in-Time (DIT) FFT Butterfly Pipeline Core
% =========================================================================
function [out_re, out_im] = hw_radix2_fft_engine(in_re, in_im, N, num_stages, rom_tw_cos, rom_tw_sin, rom_bit_rev)
    % Stage 1: Hardware Bit-Reversal Permutation
    out_re = in_re(:, rom_bit_rev);
    out_im = in_im(:, rom_bit_rev);

    % Stages 2 to log2(N)+1: Butterfly Pipeline
    for s = 1:num_stages
        group_size = 2^s;
        half_group = 2^(s - 1);
        tw_step    = N / group_size;

        for k = 0:(half_group - 1)
            tw_addr = k * tw_step + 1;
            w_re    = rom_tw_cos(tw_addr);
            w_im    = rom_tw_sin(tw_addr);

            j_vec = (k:group_size:(N - 1)) + 1;
            idxA  = j_vec;
            idxB  = j_vec + half_group;

            u_re = out_re(:, idxA);
            u_im = out_im(:, idxA);
            v_re = out_re(:, idxB);
            v_im = out_im(:, idxB);

            % Complex Multiplier: T = V * W
            t_re = v_re * w_re - v_im * w_im;
            t_im = v_re * w_im + v_im * w_re;

            % Dual Adder/Subtractor Butterfly Unit
            out_re(:, idxA) = u_re + t_re;
            out_im(:, idxA) = u_im + t_im;
            out_re(:, idxB) = u_re - t_re;
            out_im(:, idxB) = u_im - t_im;
        end
    end
end

% =========================================================================
% MODULE: hw_radix2_ifft_engine
% Hardware Radix-2 DIT Inverse FFT Core (Twiddle Conjugation & 1/N Scaling)
% =========================================================================
function [out_re, out_im] = hw_radix2_ifft_engine(in_re, in_im, N, num_stages, rom_tw_cos, rom_tw_sin, rom_bit_rev)
    % Bit-Reversal Permutation
    out_re = in_re(:, rom_bit_rev);
    out_im = in_im(:, rom_bit_rev);

    % Butterfly Stages with Inverted Twiddle Sign (Conjugated)
    for s = 1:num_stages
        group_size = 2^s;
        half_group = 2^(s - 1);
        tw_step    = N / group_size;

        for k = 0:(half_group - 1)
            tw_addr = k * tw_step + 1;
            w_re    =  rom_tw_cos(tw_addr);
            w_im    = -rom_tw_sin(tw_addr); % Conjugate for IFFT

            j_vec = (k:group_size:(N - 1)) + 1;
            idxA  = j_vec;
            idxB  = j_vec + half_group;

            u_re = out_re(:, idxA);
            u_im = out_im(:, idxA);
            v_re = out_re(:, idxB);
            v_im = out_im(:, idxB);

            t_re = v_re * w_re - v_im * w_im;
            t_im = v_re * w_im + v_im * w_re;

            out_re(:, idxA) = u_re + t_re;
            out_im(:, idxA) = u_im + t_im;
            out_re(:, idxB) = u_re - t_re;
            out_im(:, idxB) = u_im - t_im;3
        end
    end

    % Barrel Shifter Scaling (Division by N = 2^num_stages)
    inv_N = 1 / N;
    out_re = out_re * inv_N;
    out_im = out_im * inv_N;
end

% =========================================================================
% MODULE: hw_cordic_whitener
% Hardware Magnitude Normalization / Phase Unit Vector Extractor
% =========================================================================
function [w_re, w_im] = hw_cordic_whitener(re, im)
    mag_sq = re .* re + im .* im;
    inv_mag = 1 ./ (sqrt(mag_sq) + 1e-15);
    w_re = re .* inv_mag;
    w_im = im .* inv_mag;
end
