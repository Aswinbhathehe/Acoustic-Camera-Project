clc;
clear;
close all;

%% constants
c=343;
Fs=19600;

%% Defining Array Geometry (96-element Fermat spiral)
numMics = 48;
Mic_array = zeros(numMics, 2);
maxRadius = 0.18; % 18 cm radius (36 cm total aperture)
goldenAngle = pi * (3 - sqrt(5)); % ~137.5 degrees in radians
for n = 1:numMics
    r = maxRadius * sqrt((n - 1) / (numMics - 1));
    theta = (n - 1) * goldenAngle;
    Mic_array(n, 1) = r * cos(theta);
    Mic_array(n, 2) = r * sin(theta);
end

figure;
scatter(Mic_array(:,1), Mic_array(:,2), 40, 'filled');
axis equal;
grid on;
title('Fermat spiral microphone array');

%% Simulating Signal for Testing (moving, multi-tone source)
durationSec = 10;
t = (0:1/Fs:durationSec-1/Fs);
L = numel(t);

trueThetaX_start = -35;
trueThetaY_start =  20;
trueThetaX_end   =  35;
trueThetaY_end   = -20;

thetaX_t = linspace(trueThetaX_start, trueThetaX_end, L);
thetaY_t = linspace(trueThetaY_start, trueThetaY_end, L);

rng(1);
numTones   = 5;
freqRange  = [100, 10000];  % Hz (Kept below Fs/2 to avoid Nyquist aliasing)
toneFreqs  = freqRange(1) + diff(freqRange)*rand(1,numTones);
toneAmps   = 0.5 + 0.5*rand(1,numTones);
tonePhases = 2*pi*rand(1,numTones);

srcSignal = zeros(1, L);
for k = 1:numTones
    srcSignal = srcSignal + toneAmps(k)*sin(2*pi*toneFreqs(k)*t + tonePhases(k));
end
srcSignal = srcSignal / numTones;

sig = zeros(numMics, L);
for n = 1:numMics
    tau_n = (Mic_array(n,1)*sin(deg2rad(thetaX_t)) + ...
             Mic_array(n,2)*sin(deg2rad(thetaY_t))) / c;
    sig(n,:) = fractionalShift(srcSignal, tau_n*Fs) + .25*randn(1,L);
end

%% Real-time source tracking via Frequency-Domain Beamforming
%
% WHY THIS IS EVEN FASTER NOW:
%   By adopting the flat grid and pre-calculated tauGrid from the SRP-PHAT 
%   method, we eliminated the nested az/el loops completely.
%   Now, the frame beamformer only does ONE Fast Fourier Transform, grabs
%   ONE column of numbers, and does ONE matrix multiplication (weights' * X_f)
%   to instantly evaluate all 441 angles simultaneously.

azRange = -40:4:40;  % thetaX sweep, degrees
elRange = -40:4:40;  % thetaY sweep, degrees
nAz = numel(azRange);
nEl = numel(elRange);

[ELg, AZg] = ndgrid(elRange, azRange);
azFlat = AZg(:);
elFlat = ELg(:);
nAngles = numel(azFlat);

sinAz = sin(deg2rad(azFlat));
sinEl = sin(deg2rad(elFlat));
% Pre-calculate delays for all mics across all angles (numMics x nAngles)
tauGrid = (Mic_array(:,1)*sinAz' + Mic_array(:,2)*sinEl') / c;  

% Freq-Domain needs to lock onto a specific frequency. 
% We will target the first tone generated in the multi-tone mix.
targetFreq = toneFreqs(1); 

frameLen = round(0.1 * Fs); % 10 fps (Change to 0.5 * Fs to perfectly match SRP script timing)
N = frameLen;

hop = frameLen;
frameStarts = 1:hop:(L - frameLen + 1);
nFrames = numel(frameStarts);

frameProcTime = zeros(1, nFrames);

figure('Name', 'Real-time Freq-Domain tracking');
totalTimer = tic;

for f = 1:nFrames
    frameTimer = tic;

    idx = frameStarts(f):frameStarts(f) + frameLen - 1;
    sigFrame = single(sig(:, idx));   % numMics x N

    % Call the newly vectorized, flattened frequency-domain power function
    powerFlat = fdsPower(sigFrame, Fs, targetFreq, tauGrid);
    powerMap = reshape(powerFlat, nEl, nAz);

    [~, linIdx] = max(powerMap(:));
    [iEl, iAz] = ind2sub(size(powerMap), linIdx);
    estThetaX = azRange(iAz);
    estThetaY = elRange(iEl);

    frameProcTime(f) = toc(frameTimer);
    frameTime = t(idx(1));

    imagesc(azRange, elRange, powerMap);
    set(gca, 'YDir', 'normal');
    axis equal tight;
    xlabel('\theta_x (deg)'); ylabel('\theta_y (deg)');
    colorbar;
    title({sprintf('Time: %.1f s / %.1f s | Source: (%.1f\\circ, %.1f\\circ)', ...
        frameTime, durationSec, estThetaX, estThetaY), ...
        sprintf('Proc time: %.1f ms/frame', frameProcTime(f)*1000)});
    hold on;
    plot(estThetaX, estThetaY, 'w+', 'MarkerSize', 16, 'LineWidth', 2);
    hold off;
    drawnow;
end

totalProcTime = toc(totalTimer);
fprintf('\nFreq-Domain tracking: %d frames processed in %.2f s (avg %.1f ms/frame, %.1f frames/sec)\n', ...
    nFrames, totalProcTime, 1000*mean(frameProcTime), nFrames/totalProcTime);

%% Core Frequency-Domain power computation (replaces nested loops)

function powerFlat = fdsPower(sigFrame, Fs, targetFreq, tauGrid)
    % sigFrame:  numMics x N (single)
    % tauGrid:   numMics x nAngles, geometrically predicted lag

    [~, N] = size(sigFrame);
    
    % Transform to frequency domain
    SIG = fft(sigFrame, [], 2);
    f = (0:N-1)*(Fs/N);
    
    % Find closest bin to target frequency
    [~, freqIdx] = min(abs(f - targetFreq));
    omega = 2 * pi * f(freqIdx);
    
    % Extract the specific complex frequency bin for all mics (numMics x 1)
    X_f = SIG(:, freqIdx);
    
    % Compute steering weights vector for ALL angles simultaneously
    % Weights matrix size: numMics x nAngles
    % We use -1j so the complex conjugate transpose (') flips it to +1j
    weights = exp(-1j * omega * tauGrid);
    
    % Massive inner product:
    % (nAngles x numMics) * (numMics x 1) = (nAngles x 1)
    y_f = weights' * X_f;
    
    % Power is the squared absolute magnitude of the coherently summed signals
    powerFlat = abs(y_f).^2;
end

function shifted = fractionalShift(x, nSamples)
% Used only to build the simulated test signal.
    L = numel(x);
    origIdx = 1:L;
    nSamples = reshape(nSamples, 1, []);
    queryIdx = origIdx - nSamples;
    shifted = interp1(origIdx, double(x), queryIdx, 'linear', 0);
    shifted = cast(shifted, 'like', x);
end