clc;
clear;
close all;

%% 1. Constants & System Parameters
c = 343;                % Speed of sound (m/s)
Fs = 44100;             % Sampling rate (Hz)
numMics = 96;           % 96-element array
maxRadius = 0.18;       % 36 cm aperture (18 cm radius)

%% 2. Fermat Spiral Array Geometry (96 Elements)
Mic_array = zeros(numMics, 2);
goldenAngle = pi * (3 - sqrt(5));  % ~137.5077 degrees in radians

for n = 1:numMics
    r = maxRadius * sqrt((n - 1) / (numMics - 1));
    theta = (n - 1) * goldenAngle;
    Mic_array(n, 1) = r * cos(theta);
    Mic_array(n, 2) = r * sin(theta);
end

%% 3. Scan Grid Definition (Integers)
azRange = int16(-40:2:40);  % 41 Azimuth angles (degrees)
elRange = int16(-40:2:40);  % 41 Elevation angles (degrees)
nAz = numel(azRange);
nEl = numel(elRange);
nAngles = nAz * nEl;

[ELg, AZg] = ndgrid(double(elRange), double(azRange));
azFlat = AZg(:);
elFlat = ELg(:);

%% 4. Pre-compute Fixed-Point Delays (Integer + Q8 Fractional LUT)
% Q8 format: 1.0 = 256
sinAz = sin(deg2rad(azFlat));
sinEl = sin(deg2rad(elFlat));

% Propagation delays (seconds) across all 96 mics and 1681 angles:
tauGrid = (Mic_array(:, 1) * sinAz' + Mic_array(:, 2) * sinEl') / c;

% Delay in samples (continuous):
delaySamples = tauGrid * Fs;

% Fixed-point representation:
% d_int: integer sample shift (int16)
% w_frac: Q8 fractional interpolation weight in range [0, 256] (int16)
d_int = int16(floor(delaySamples));
w_frac = int16(round((delaySamples - double(d_int)) * 256));

%% 5. Test Input: Multichannel Fixed-Point Audio Buffer (int16)
% Frame length: 100 ms (4410 samples)
L = round(0.1 * Fs);

% Synthetic integer test packet received at (+20 deg, -10 deg) for numerical validation
testThetaX = 20;
testThetaY = -10;
tau_test = (Mic_array(:, 1) * sin(deg2rad(testThetaX)) + Mic_array(:, 2) * sin(deg2rad(testThetaY))) / c;
testDelaysSamples = tau_test * Fs;

% Create incoming integer audio buffer (delayed arrival per mic)
sig_int16 = zeros(numMics, L, 'int16');
basePulse = int16(16000 * sin(2 * pi * 2500 * (0:L-1) / Fs));  % Int16 audio pulse

for n = 1:numMics
    shift_val = round(testDelaysSamples(n));
    srcIdx = (1:L) - shift_val;  % Wave arrived at t - delay
    valid = srcIdx >= 1 & srcIdx <= L;
    sig_int16(n, valid) = basePulse(srcIdx(valid));
end

%% 6. Run Fixed-Point Time-Domain Beamforming Grid Scan
fprintf('====================================================\n');
fprintf('  Fixed-Point Time-Domain Beamforming (96 Mics)     \n');
fprintf('====================================================\n');
fprintf('Input Audio Buffer Size : %d channels x %d samples (int16)\n', numMics, L);
fprintf('Total Candidate Angles  : %d directions (41x41 grid)\n', nAngles);
fprintf('Arithmetic Precision    : int16 (Audio/LUT), int32 (DAS), int64 (Energy)\n\n');

tic;
[estThetaX, estThetaY, maxEnergy, powerMap_int64] = runTDSFixedPoint(sig_int16, d_int, w_frac, azRange, elRange);
procTime = toc;

%% 7. Output Results (Pure Numerical / Fixed-Point)
fprintf('--- Localization Results ---\n');
fprintf('Target Test Angle       : (theta_X = %d deg, theta_Y = %d deg)\n', testThetaX, testThetaY);
fprintf('Estimated Angle (DOA)   : (theta_X = %d deg, theta_Y = %d deg)\n', estThetaX, estThetaY);
fprintf('Peak Fixed-Point Energy : %ld (int64)\n', maxEnergy);
fprintf('Processing Execution Time: %.3f seconds (%.2f ms/direction)\n', procTime, (procTime / double(nAngles)) * 1000);
fprintf('====================================================\n');

%% 8. Export Coefficients for FPGA ($readmemh format)
fprintf('Exporting ROM coefficients for FPGA...\n');
fileID = fopen('coeffs_rom.mem', 'w');
for k = 1:nAngles
    line_hex = '';
    for n = 1:numMics
        % Mask to ensure lengths
        d = bitand(int16(d_int(n, k)), 63);       % 6 bits
        w = bitand(int16(w_frac(n, k)), 1023);    % 10 bits
        % Pack: [d (6 bits) | w (10 bits)]
        packed = bitor(bitshift(d, 10), w);
        % Append as 4 hex characters
        line_hex = [line_hex, dec2hex(packed, 4)];
    end
    fprintf(fileID, '%s\n', line_hex);
end
fclose(fileID);
fprintf('Exported coeffs_rom.mem successfully.\n');



function [estThetaX, estThetaY, maxEnergy, powerMap_int64] = runTDSFixedPoint(sig_int16, d_int, w_frac, azRange, elRange)
[numMics, L] = size(sig_int16);
nAz = numel(azRange);
nEl = numel(elRange);
nAngles = nAz * nEl;

powerMap_flat = zeros(nAngles, 1, 'int64');

% Loop through each candidate direction
for k = 1:nAngles
    d_k = d_int(:, k);
    w_k = w_frac(:, k);
    
    % Fixed-point Delay-and-Sum accumulator in int32
    beamOut_int32 = zeros(1, L, 'int32');
    
    for n = 1:numMics
        % Advance in time by d_k(n) to undo propagation delay
        shift_int = d_k(n);
        frac_weight = w_k(n);
        
        % Shifted channel using Q8 fixed-point interpolation
        shifted_n = fixedPointShiftQ8(sig_int16(n, :), shift_int, frac_weight, L);
        
        % Coherent sum across 96 channels
        beamOut_int32 = beamOut_int32 + int32(shifted_n);
    end
    
    % Fixed-point sum of squares in int64
    powerMap_flat(k) = sum(int64(beamOut_int32) .* int64(beamOut_int32));
end

powerMap_int64 = reshape(powerMap_flat, [nEl, nAz]);

[maxEnergy, maxIdx] = max(powerMap_flat);
[iEl_opt, iAz_opt] = ind2sub([nEl, nAz], maxIdx);

estThetaX = azRange(iAz_opt);
estThetaY = elRange(iEl_opt);
end

function y = fixedPointShiftQ8(x, shift_int, frac_weight, L)
y = zeros(1, L, 'int16');
w2 = int32(frac_weight);
w1 = int32(256 - frac_weight);

% Source indices shifted backward to advance signal
srcIdx = (1:L) + double(shift_int);
validMask = (srcIdx >= 1) & (srcIdx < L);

if any(validMask)
    idx = srcIdx(validMask);
    val1 = int32(x(idx));
    val2 = int32(x(idx + 1));
    
    % Fixed-point linear interpolation: y = ((256 - w)*x1 + w*x2) >> 8
    interp_val = bitshift(w1 .* val1 + w2 .* val2, -8);
    y(validMask) = int16(interp_val);
end
end