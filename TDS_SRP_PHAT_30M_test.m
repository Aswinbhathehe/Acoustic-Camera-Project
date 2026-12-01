clc;
clear;
close all;

%% constants

c=343;
Fs=44100;

%% Defining Array Geometry (N-element Fermat spiral)

numMics = 30;
Mic_array = zeros(numMics, 2);
maxRadius = 0.12;                               % *2 for aperature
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


%% Simulating Signal for Testing (moving, multi-frquency source)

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
numTones   = 10;
freqRange  = [1000, 9000];  % Hz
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


%% Validation of beam-formed reconstruction with original generated signal

valDurSec = 0.2;
valLen = min(round(valDurSec * Fs), L);
valIdx = 1:valLen;

thetaX0 = thetaX_t(1);
thetaY0 = thetaY_t(1);
tau0 = steeringDelays(Mic_array, thetaX0, thetaY0, c);

beamOut = zeros(1, valLen);
for n = 1:numMics
    % Beamforming : Undo mic n's propagation delay: sig(n,:) was built as fractionalShift(srcSignal, tau*Fs), i.e. delayed by tau0(n); shifting by -tau0(n)*Fs advances it back to align with the original source.
    beamOut = beamOut + fractionalShift(sig(n, valIdx), -tau0(n) * Fs);
end
beamOut = beamOut / numMics;

figure('Name', 'Beamforming validation');
plot(t(valIdx), srcSignal(valIdx), 'k--', 'DisplayName', 'Original source');
hold on;
plot(t(valIdx), beamOut, 'r-', 'DisplayName', 'Beamformed output');
hold off;
xlabel('Time (s)'); ylabel('Amplitude');
title('Steered beam should reconstruct the source waveform');
legend('show');


%% Real-time source tracking via SRP-PHAT (GCC cross-correlation)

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

% Mic pairs used for cross-correlation (i<j only; j-i pairs are recovered by symmetry, gcc_ji(lag) = gcc_ij(-lag), handled with the factor of 2 below)
[pairI, pairJ] = find(triu(true(numMics), 1));
numPairs = numel(pairI);

% Predicted inter-mic time-lag (samples) for every pair, every candidate angle Positive tau_n = mic n receives later (same convention as steeringDelays).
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

frameProcTime = zeros(1, nFrames);

figure('Name', 'Real-time TDS tracking (SRP-PHAT)');
totalTimer = tic;

for f = 1:nFrames
    frameTimer = tic;
    
    idx = frameStarts(f):frameStarts(f) + frameLen - 1;
    sigFrame = single(sig(:, idx));   % numMics x N
    
    powerFlat = srpPhatPower(sigFrame, pairI, pairJ, gccColIdx, lagAxis, lagSamplesGrid, maxLagSamples);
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