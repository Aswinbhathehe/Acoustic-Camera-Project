
% delay-and-sum beamforming over the scan grid, and checks:
%   1) DOA error   <= doaTol_deg        (did it find the right direction?)
%   2) Beamwidth   <= maxBW_deg         (is the beam narrow enough?)
%   3) Sidelobe    >= minPSLR_dB below the peak (is the map clean?)
% A frequency PASSES when >= 90% of trials meet all three.
clc; clear; close all;
rng(1);                                   % reproducible random errors

%% 1. USER SETTINGS ---------------------------------------------------
fStart  = 1000;          % sweep start (Hz)
fEnd    = 8000;          % sweep end   (Hz)
fStep   = 250;           % sweep step  (Hz)
askUser = false;         % true = prompt for start / end / step in the console

levels_dB     = [0 10 20 30 50 70];  % source levels to test (dB SPL at the array)
refLevel_dB   = 50;              % level used for the printed table / plots
micNoiseSPL_dB = 28.5;           % mic noise floor = 94 dB - 65.5 dB SNR (SPH1668)
ambientSPL_dB  = -inf;           % room noise (dB SPL), e.g. 40 for a quiet room.
% -inf = ignore. Treated as independent noise on
% every mic, which is a conservative approximation.

% Pass / fail thresholds
doaTol_deg  = 3;         % max allowed direction error (deg)
maxBW_deg   = 40;        % max allowed -3 dB beamwidth (deg)
minPSLR_dB  = 6;         % min peak-to-sidelobe ratio (dB); < 10 dB = marginal
passRate    = 0.9;       % fraction of trials that must succeed for PASS
marginalRate = 0.5;      % fraction for MARGINAL

% Array
c         = 343;         % speed of sound (m/s)
Fs        = 44100;       % sampling rate (Hz)
numMics   = 30;
maxRadius = 0.12;        % spiral radius (m), same as mic_geometry_30.m

% Test conditions
testDirs  = [0 0; 20 -10; -25 15; 30 30];   % [azimuth elevation] in deg
nTrials   = 5;           % random trials per direction (mic errors, noise, phase)
frameSec  = 0.1;         % analysis frame (s)
gainStd_dB = 0.5;        % mic-to-mic gain mismatch (std, dB)
posStd_m   = 0.5e-3;     % mic placement error (std, m)

% Scan grid
stepDeg  = 1;
azRange  = -40:stepDeg:40;
elRange  = -40:stepDeg:40;

if askUser
    fStart = input('Start frequency (Hz): ');
    fEnd   = input('End frequency (Hz): ');
    fStep  = input('Step (Hz): ');
end
freqs = fStart:fStep:fEnd;
if freqs(end) < fEnd, freqs(end+1) = fEnd; end
assert(max(freqs) < Fs/2, 'Highest frequency must be below Fs/2.');

%% 2. Array geometry (Fermat spiral) -----------------------------------
goldenAngle = pi * (3 - sqrt(5));
n = (0:numMics-1)';
r = maxRadius * sqrt(n / (numMics - 1));
theta = n * goldenAngle;
Mic_array = [r .* cos(theta), r .* sin(theta)];

%% 3. Scan grid and nominal delays -------------------------------------
[ELg, AZg] = ndgrid(elRange, azRange);
azAll = AZg(:);  elAll = ELg(:);
sinAz = sin(deg2rad(azAll));
sinEl = sin(deg2rad(elAll));
tauGrid = (sinAz * Mic_array(:,1)' + sinEl * Mic_array(:,2)') / c;  % nAng x N

L = round(frameSec * Fs);

%% 4. Sweep ------------------------------------------------------------
nF = numel(freqs);  nL = numel(levels_dB);  nD = size(testDirs, 1);
succ   = zeros(nF, nL);
errDOA = nan(nF, nL);
pslr   = nan(nF, nL);
bwidth = nan(nF, nL);

fprintf('Sweeping %d frequencies x %d levels x %d directions x %d trials...\n', ...
    nF, nL, nD, nTrials);
tic;
for i = 1:nF
    f = freqs(i);
    S = exp(1j * 2*pi * f * tauGrid);            % steering matrix (nAng x N)
    rNull = 1.22 * (c / f) / (2 * maxRadius);    % first-null radius in sin-space
    for j = 1:nL
        noiseSPL_dB = 10*log10(10^(micNoiseSPL_dB/10) + 10^(ambientSPL_dB/10));
        snr_dB = levels_dB(j) - noiseSPL_dB;     % tone vs total noise, per mic
        nT = nD * nTrials;
        e = zeros(nT,1); p = nan(nT,1); b = zeros(nT,1); ok = false(nT,1);
        k = 0;
        for d = 1:nD
            for tr = 1:nTrials
                k = k + 1;
                gains    = 10.^(gainStd_dB * randn(numMics,1) / 20);
                Mic_true = Mic_array + posStd_m * randn(numMics, 2);
                [e(k), p(k), b(k)] = runTrial(f, S, sinAz, sinEl, azAll, elAll, ...
                    testDirs(d,1), testDirs(d,2), Mic_true, gains, snr_dB, ...
                    Fs, L, c, rNull, stepDeg);
                ok(k) = e(k) <= doaTol_deg && b(k) <= maxBW_deg && ...
                    (isnan(p(k)) || p(k) >= minPSLR_dB);
            end
        end
        succ(i,j)   = mean(ok);
        errDOA(i,j) = mean(e);
        pslr(i,j)   = mean(p, 'omitnan');
        bwidth(i,j) = mean(b);
    end
end
fprintf('Done in %.1f s\n\n', toc);

%% 5. Report at the reference level ------------------------------------
[~, jRef] = min(abs(levels_dB - refLevel_dB));
fprintf('Results at %d dB SPL source level\n', levels_dB(jRef));
fprintf('Thresholds: DOA <= %g deg, beamwidth <= %g deg, sidelobe >= %g dB\n', ...
    doaTol_deg, maxBW_deg, minPSLR_dB);
fprintf('%8s %9s %10s %10s %10s  %s\n', 'Freq(Hz)', 'Success', 'DOA err', 'Sidelobe', 'Beamwidth', 'Verdict');
verdict = strings(nF, 1);
for i = 1:nF
    if succ(i,jRef) >= passRate,         verdict(i) = "PASS";
    elseif succ(i,jRef) >= marginalRate, verdict(i) = "MARGINAL";
    else,                                verdict(i) = "FAIL";
    end
    if isnan(pslr(i,jRef)), pTxt = '   n/a'; else, pTxt = sprintf('%6.1f dB', pslr(i,jRef)); end
    fprintf('%8d %8.0f%% %7.2f deg %10s %7.1f deg  %s\n', freqs(i), ...
        100*succ(i,jRef), errDOA(i,jRef), pTxt, bwidth(i,jRef), verdict(i));
end
fprintf('(Sidelobe n/a = beam wider than the scan area, so no sidelobe region exists.)\n\n');

% Usable band(s): contiguous PASS ranges
okF = (verdict == "PASS");
dd = diff([0; okF(:); 0]);
st = find(dd == 1);  en = find(dd == -1) - 1;
if isempty(st)
    fprintf('No frequency passed at %d dB SPL.\n', levels_dB(jRef));
else
    for q = 1:numel(st)
        fprintf('Usable band at %d dB SPL: %g - %g Hz\n', levels_dB(jRef), freqs(st(q)), freqs(en(q)));
    end
end

%% 6. Plots ------------------------------------------------------------
figure('Name', 'Sweep test', 'Position', [100 100 1100 700]);

subplot(2,2,1);
imagesc(levels_dB, freqs/1000, succ); axis xy; colorbar; caxis([0 1]);
xlabel('Source level (dB SPL)'); ylabel('Frequency (kHz)');
title('Success rate (1 = always detected)');

subplot(2,2,2);
plot(freqs/1000, errDOA(:,jRef), 'o-', 'LineWidth', 1.5); hold on;
yline(doaTol_deg, '--r'); grid on;
xlabel('Frequency (kHz)'); ylabel('Mean DOA error (deg)');
title(sprintf('DOA error at %d dB SPL', levels_dB(jRef)));

subplot(2,2,3);
plot(freqs/1000, pslr(:,jRef), 'o-', 'LineWidth', 1.5); hold on;
yline(minPSLR_dB, '--r'); grid on;
xlabel('Frequency (kHz)'); ylabel('Peak-to-sidelobe (dB)');
title('Sidelobe level (higher = cleaner)');

subplot(2,2,4);
plot(freqs/1000, bwidth(:,jRef), 'o-', 'LineWidth', 1.5); hold on;
yline(maxBW_deg, '--r'); grid on;
xlabel('Frequency (kHz)'); ylabel('Beamwidth (deg)');
title('Approx. -3 dB beamwidth');

%% 7. Save results -----------------------------------------------------
fid = fopen('sweep_results.csv', 'w');
fprintf(fid, 'freq_Hz,level_dBSPL,success_rate,mean_doa_err_deg,mean_sidelobe_dB,mean_beamwidth_deg\n');
for i = 1:nF
    for j = 1:nL
        fprintf(fid, '%g,%g,%.3f,%.3f,%.2f,%.2f\n', freqs(i), levels_dB(j), ...
            succ(i,j), errDOA(i,j), pslr(i,j), bwidth(i,j));
    end
end
fclose(fid);
disp('Saved sweep_results.csv');


%% ===================== local functions ================================
function [err, pslr_dB, bw_deg] = runTrial(f, S, sinAz, sinEl, azAll, elAll, ...
    azT, elT, Mic_true, gains, snr_dB, Fs, L, c, rNull, stepDeg)
% Simulate one tone from (azT, elT), beamform, and measure the result.
t   = (0:L-1) / Fs;
w   = 0.5 - 0.5*cos(2*pi*(0:L-1) / (L-1));          % Hann window
tau = (Mic_true(:,1) * sin(deg2rad(azT)) + Mic_true(:,2) * sin(deg2rad(elT))) / c;

% Tone arriving with per-mic delay, per-mic gain error, random phase
x = gains .* cos(2*pi*f*(t - tau) + 2*pi*rand);
sigma = sqrt(0.5 * 10^(-snr_dB/10));                % tone power = 0.5
x = x + sigma * randn(size(x));

% Single-bin DFT at f for every mic, then steer and sum
X  = (x .* w) * exp(-1j*2*pi*f*t).';                % N x 1
P  = abs(S * X).^2;                                  % power map
Pn = P / max(P);

[~, idx] = max(P);
err = hypot(azAll(idx) - azT, elAll(idx) - elT);

% Sidelobe: highest peak outside the first-null radius around the max
rr  = hypot(sinAz - sinAz(idx), sinEl - sinEl(idx));
out = rr > rNull;
if any(out), pslr_dB = -10*log10(max(Pn(out))); else, pslr_dB = NaN; end

% Approx. -3 dB beamwidth: equivalent-circle diameter of the half-power area
bw_deg = 2 * sqrt(sum(Pn >= 0.5) * stepDeg^2 / pi);
end