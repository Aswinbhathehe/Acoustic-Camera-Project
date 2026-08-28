clc;
clear;
close all;

%% constants

c=343;
Fs=9800;

%% Defining Array Geometry (N-element Fermat spiral)

numMics = 96/2;
Mic_array = zeros(numMics, 2);
maxRadius = 0.18;                               % 36cm aperature 
goldenAngle = pi * (3 - sqrt(5));               % ~137.5 degrees in radians
for n = 1:numMics
    r = maxRadius * sqrt((n - 1) / (numMics - 1));
    theta = (n - 1) * goldenAngle;

    Mic_array(n, 1) = r * cos(theta);
    Mic_array(n, 2) = r * sin(theta);
end

scatter(Mic_array(:,1), Mic_array(:,2));
axis equal;
grid on;
title('Fermat spiral microphone array');


%% Simulating Signal for Testing (TWO moving, multi-tone sources)
%
% Source 1: sweeps along one diagonal, top-left-ish -> bottom-right-ish
% Source 2: sweeps along the OTHER diagonal, starting at the top-right
%           corner and moving to the bottom-left corner.

durationSec = 10;
t = (0:1/Fs:durationSec-1/Fs);
L = numel(t);

% ---- Source 1 trajectory (unchanged) ----
trueThetaX1_start = -35;
trueThetaY1_start =  20;

trueThetaX1_end   =  35;
trueThetaY1_end   = -20;

thetaX1_t = linspace(trueThetaX1_start, trueThetaX1_end, L);
thetaY1_t = linspace(trueThetaY1_start, trueThetaY1_end, L);

% ---- Source 2 trajectory (new): top-right corner -> bottom-left corner ----
trueThetaX2_start =  -35;
trueThetaY2_start =  -20;

trueThetaX2_end   = -35;
trueThetaY2_end   = -20;

thetaX2_t = linspace(trueThetaX2_start, trueThetaX2_end, L);
thetaY2_t = linspace(trueThetaY2_start, trueThetaY2_end, L);

% ---- Source 1 waveform ----
rng(1);
numTones   = 5;
freqRange  = [100, 10000];  % Hz
toneFreqs  = freqRange(1) + diff(freqRange)*rand(1,numTones);
toneAmps   = .5 + 0.5*rand(1,numTones);
tonePhases = 2*pi*rand(1,numTones);

srcSignal1 = zeros(1, L);
for k = 1:numTones
    srcSignal1 = srcSignal1 + toneAmps(k)*sin(2*pi*toneFreqs(k)*t + tonePhases(k));
end
srcSignal1 = srcSignal1 / numTones;

% ---- Source 2 waveform (different tone bank so it's distinguishable) ----
rng(2);
toneFreqs2  = freqRange(1) + diff(freqRange)*rand(1,numTones);
toneAmps2   = 01 + 0.5*rand(1,numTones);
tonePhases2 = 2*pi*rand(1,numTones);

srcSignal2 = zeros(1, L);
for k = 1:numTones
    srcSignal2 = srcSignal2 + toneAmps2(k)*sin(2*pi*toneFreqs2(k)*t + tonePhases2(k));
end
srcSignal2 = srcSignal2 / numTones;

% ---- Mix both sources (each with its own per-mic propagation delay) into
%      every mic channel, then add sensor noise ----
sig = zeros(numMics, L);
for n = 1:numMics
    tau1_n = (Mic_array(n,1)*sin(deg2rad(thetaX1_t)) + ...
              Mic_array(n,2)*sin(deg2rad(thetaY1_t))) / c;
    tau2_n = (Mic_array(n,1)*sin(deg2rad(thetaX2_t)) + ...
              Mic_array(n,2)*sin(deg2rad(thetaY2_t))) / c;

    sig(n,:) = fractionalShift(srcSignal1, tau1_n*Fs) + ...
               fractionalShift(srcSignal2, tau2_n*Fs) + ...
               .25*randn(1,L);
end


%% Validation: does a beam steered at the TRUE angle reconstruct the source?
%
% Quick sanity check, independent of the SRP-PHAT tracking loop below:
% steer a plain time-domain delay-and-sum beam at Source 1's true
% direction (angle is ~constant over this short window since the source
% sweeps slowly across the full 10 s) and overlay it on Source 1's
% original waveform. Because Source 2 is coming from a different
% direction, steering at Source 1 will suppress most of Source 2's
% energy (it doesn't line up in phase across mics), so the beam should
% still line up closely with srcSignal1.

valDurSec = 0.2;                      % validation window length, seconds
valLen = min(round(valDurSec * Fs), L);
valIdx = 1:valLen;

thetaX0 = thetaX1_t(1);                % Source 1's true angle at t=0
thetaY0 = thetaY1_t(1);
tau0 = steeringDelays(Mic_array, thetaX0, thetaY0, c);   % numMics x 1, seconds

beamOut = zeros(1, valLen);
for n = 1:numMics
    % Undo mic n's propagation delay for Source 1: sig(n,:) contains a
    % mixture, but shifting by -tau0(n)*Fs re-aligns Source 1's copy
    % across mics (Source 2 stays misaligned and partially cancels).
    beamOut = beamOut + fractionalShift(sig(n, valIdx), -tau0(n) * Fs);
end
beamOut = beamOut / numMics;

figure('Name', 'Beamforming validation');
plot(t(valIdx), srcSignal1(valIdx), 'k--', 'DisplayName', 'Original source 1');
hold on;
plot(t(valIdx), beamOut, 'r-', 'DisplayName', 'Beamformed output (steered at src 1)');
hold off;
xlabel('Time (s)'); ylabel('Amplitude');
title('Steered beam should reconstruct Source 1''s waveform');
legend('show');


%% Real-time source tracking via SRP-PHAT (GCC cross-correlation)
%
% WHY THIS IS FAST:
%   The old approach shifted every mic's raw signal (length frameLen)
%   toward every candidate angle and summed -> cost scales as
%   numMics * frameLen * nAngles, and it materialized several arrays of
%   that size per chunk (huge memory traffic -> 8-14 s/frame).
%
%   SRP-PHAT instead computes the cross-correlation between every mic
%   PAIR once per frame (cost ~ numMics^2 * frameLen, independent of the
%   angle grid), then for each candidate angle it just looks up/
%   interpolates the correlation value at the geometrically-predicted
%   time-lag between that pair. The angle loop becomes
%   numMics^2 * nAngles cheap interpolations instead of
%   numMics * frameLen * nAngles full-signal shifts.
%
%   Only a small window of lags (set by the array's physical aperture,
%   a few tens of samples) is ever needed, so no huge lookup tables.
%
% TWO SOURCES: the power map now generally has two peaks (one per
% source). After finding the global max, we suppress a neighborhood
% around it and take the next max as the second source estimate.

azRange = -40:2:40;  % thetaX sweep, degrees
elRange = -40:2:40;  % thetaY sweep, degrees
nAz = numel(azRange);
nEl = numel(elRange);

[ELg, AZg] = ndgrid(elRange, azRange);
azFlat = AZg(:);
elFlat = ELg(:);
nAngles = numel(azFlat);

sinAz = sin(deg2rad(azFlat));
sinEl = sin(deg2rad(elFlat));
tauGrid = (Mic_array(:,1)*sinAz' + Mic_array(:,2)*sinEl') / c;  % numMics x nAngles, seconds

% Mic pairs used for cross-correlation (i<j only; j-i pairs are recovered
% by symmetry, gcc_ji(lag) = gcc_ij(-lag), handled with the factor of 2 below)
[pairI, pairJ] = find(triu(true(numMics), 1));
numPairs = numel(pairI);

% Predicted inter-mic time-lag (samples) for every pair, every candidate angle.
% Positive tau_n = mic n receives later (same convention as steeringDelays).
lagSamplesGrid = single((tauGrid(pairI,:) - tauGrid(pairJ,:)) * Fs);  % numPairs x nAngles

frameLen = round(0.1 * Fs);
N = frameLen;

% Only need cross-correlation values within the max lag the array geometry
% can ever produce (a few tens of samples), not the full +-N range.
maxLagSamples = ceil(max(abs(lagSamplesGrid(:)))) + 2;
lagAxis = -maxLagSamples:maxLagSamples;      % 1 x nLags (small)
gccColIdx = mod(lagAxis, N) + 1;             % circular index into ifft output

hop = frameLen;
frameStarts = 1:hop:(L - frameLen + 1);
nFrames = numel(frameStarts);

saveAnimation = false;
gifFile = 'tds_tracking.gif';

% Radius (in degrees, on the az/el grid) suppressed around the first peak
% before searching for the second peak. Should be a bit larger than the
% mainlobe width of the array so the two peaks don't collapse into one.
peakSuppressRadiusDeg = 10;

frameProcTime = zeros(1, nFrames);

figure('Name', 'Real-time TDS tracking (SRP-PHAT), 2 sources');
totalTimer = tic;

for f = 1:nFrames
    frameTimer = tic;

    idx = frameStarts(f):frameStarts(f) + frameLen - 1;
    sigFrame = single(sig(:, idx));   % numMics x N

    powerFlat = srpPhatPower(sigFrame, pairI, pairJ, gccColIdx, lagAxis, lagSamplesGrid, maxLagSamples);
    powerMap = reshape(powerFlat, nEl, nAz);

    % --- Peak 1: global max ---
    [~, linIdx1] = max(powerMap(:));
    [iEl1, iAz1] = ind2sub(size(powerMap), linIdx1);
    estThetaX1 = azRange(iAz1);
    estThetaY1 = elRange(iEl1);

    % --- Peak 2: global max after suppressing a neighborhood around peak 1 ---
    suppressedMap = powerMap;
    distFromPeak1 = sqrt((AZg - estThetaX1).^2 + (ELg - estThetaY1).^2);
    suppressedMap(distFromPeak1 <= peakSuppressRadiusDeg) = -inf;
    [~, linIdx2] = max(suppressedMap(:));
    [iEl2, iAz2] = ind2sub(size(suppressedMap), linIdx2);
    estThetaX2 = azRange(iAz2);
    estThetaY2 = elRange(iEl2);

    frameProcTime(f) = toc(frameTimer);
    frameTime = t(idx(1));

    imagesc(azRange, elRange, powerMap);
    set(gca, 'YDir', 'normal');
    axis equal tight;
    xlabel('\theta_x (deg)'); ylabel('\theta_y (deg)');
    colorbar;
    title({sprintf('Time: %.1f s / %.1f s', frameTime, durationSec), ...
        sprintf('Src A: (%.1f\\circ, %.1f\\circ)   Src B: (%.1f\\circ, %.1f\\circ)', ...
            estThetaX1, estThetaY1, estThetaX2, estThetaY2), ...
        sprintf('Proc time: %.1f ms/frame', frameProcTime(f)*1000)});
    hold on;
    plot(estThetaX1, estThetaY1, 'w+', 'MarkerSize', 16, 'LineWidth', 2);
    plot(estThetaX2, estThetaY2, 'ro', 'MarkerSize', 14, 'LineWidth', 2);
    hold off;
    drawnow;

    if saveAnimation
        frameImg = getframe(gcf);
        [imgIdx, cmap] = rgb2ind(frame2im(frameImg), 256);
        if f == 1
            imwrite(imgIdx, cmap, gifFile, 'gif', 'LoopCount', inf, 'DelayTime', 0.05);
        else
            imwrite(imgIdx, cmap, gifFile, 'gif', 'WriteMode', 'append', 'DelayTime', 0.05);
        end
    end
end

totalProcTime = toc(totalTimer);
fprintf('\nTDS tracking: %d frames processed in %.2f s (avg %.1f ms/frame, %.1f frames/sec)\n', ...
    nFrames, totalProcTime, 1000*mean(frameProcTime), nFrames/totalProcTime);


%% Core SRP-PHAT power-map computation (replaces beamPowerBatch)

function powerFlat = srpPhatPower(sigFrame, pairI, pairJ, gccColIdx, lagAxis, lagSamplesGrid, maxLagSamples)
    % sigFrame:        numMics x N (single)
    % pairI, pairJ:    numPairs x 1, mic-pair indices (i<j)
    % gccColIdx:       1 x nLags, circular column indices into ifft(N) output
    % lagAxis:         1 x nLags, the lag (in samples) each column represents
    % lagSamplesGrid:  numPairs x nAngles, predicted (fractional) lag per pair/angle
    % maxLagSamples:   scalar, half-width of the lag window

    X = fft(sigFrame, [], 2);                        % numMics x N, complex

    R = X(pairI, :) .* conj(X(pairJ, :));             % numPairs x N, cross-power spectrum
    R = R ./ (abs(R) + eps('single'));                % PHAT whitening (robust to amplitude/noise)

    gccFull   = real(ifft(R, [], 2));                 % numPairs x N
    gccWindow = gccFull(:, gccColIdx);                 % numPairs x nLags (small)

    % Linear-interpolate gccWindow at the fractional predicted lag, for
    % every pair and every angle at once (cheap: numPairs x nAngles, not
    % numMics x frameLen x nAngles).
    lowLag = floor(lagSamplesGrid);
    frac   = lagSamplesGrid - lowLag;

    nCols  = numel(lagAxis);
    colLow  = min(max(lowLag + maxLagSamples + 1, 1), nCols - 1);
    colHigh = colLow + 1;

    numPairs = size(lagSamplesGrid, 1);
    rowIdx = (1:numPairs)';
    linLow  = rowIdx + (colLow  - 1) * numPairs;
    linHigh = rowIdx + (colHigh - 1) * numPairs;

    gccInterp = gccWindow(linLow) .* (1 - frac) + gccWindow(linHigh) .* frac;  % numPairs x nAngles

    % Sum over pairs; factor of 2 accounts for the omitted (j,i) pairs
    % (gcc_ji(lag) = gcc_ij(-lag), same contribution by symmetry).
    powerFlat = 2 * sum(gccInterp, 1)';   % nAngles x 1
end


function tau = steeringDelays(Mic_array, thetaX_d, thetaY_d, c)
% Used only by the validation plot (time-domain steer at a single fixed
% angle). The SRP-PHAT tracking loop computes its own tauGrid directly.
    u_X = sin(deg2rad(thetaX_d));
    u_Y = sin(deg2rad(thetaY_d));

    tau = (Mic_array(:,1)*u_X + Mic_array(:,2)*u_Y) / c;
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