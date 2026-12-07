%% fmcw_radar_analysis.m
% ------------------------------------------------------------------
% Post-processing and analysis script for the FMCW Radar project.
%
% What it does:
%   1. Runs FMCW_Radar_Model.slx (if present on the path) and reads
%      back the Range-Doppler Map / estimates it exported to the base
%      workspace. If the model isn't available, it falls back to an
%      equivalent pure-MATLAB simulation (same formulas, vectorized)
%      so this script is fully standalone.
%   2. Detects ALL target peaks in the Range-Doppler Map (the
%      Simulink Target_Estimation block only reports the single
%      strongest peak - see FMCW_Radar_Explanation.md) and compares
%      each estimate against the ground-truth target table.
%   3. Studies the effect of chirp bandwidth B, chirp duration
%      Tchirp, and target velocity on estimation accuracy, with
%      Monte-Carlo noise averaging, against the closed-form
%      resolution/ambiguity formulas.
%   4. Produces publication-quality plots.
% ------------------------------------------------------------------

clear; clc; close all;
fmcw_params;   % loads c, fc, B, Tchirp, Fs, Nc, Ns, targets..., noiseStd, etc.

%% ------------------------------------------------------------------
%% 1. Obtain a Range-Doppler Map: from the Simulink model if possible,
%%    else from the built-in pure-MATLAB reference simulator.
%% ------------------------------------------------------------------
haveModel = exist('FMCW_Radar_Model.slx', 'file') == 4 || exist('FMCW_Radar_Model', 'file') == 4;

if haveModel
    fprintf('Running FMCW_Radar_Model.slx ...\n');
    simOut = sim('FMCW_Radar_Model');  % side effect: assignin('base',...) in Target_Estimation
    % Target_Estimation uses coder.extrinsic('assignin') to push these
    % directly into the base workspace during simulation:
    RDM_dB    = evalin('base', 'RDM_dB_final');
    rangeAxis = evalin('base', 'rangeAxis_final');
    velAxis   = evalin('base', 'velAxis_final');

    % Ensure non-negative physical range axis even if an older .slx is loaded
    [rangeAxis, sortIdx] = sort(rangeAxis, 'ascend');
    RDM_dB = RDM_dB(sortIdx, :);
    posMask = rangeAxis >= 0;
    rangeAxis = rangeAxis(posMask);
    RDM_dB = RDM_dB(posMask, :);

    fprintf('Model-reported strongest peak: range=%.3f m, vel=%.3f m/s\n', ...
        evalin('base','rangeEst_final'), evalin('base','velEst_final'));
else
    fprintf('FMCW_Radar_Model.slx not found - using the pure-MATLAB reference simulator.\n');
    [RDM_dB, rangeAxis, velAxis] = simulate_fmcw_reference(c, fc, B, Tchirp, Fs, Nc, ...
        targetsR0, targetsV, targetsAmp, noiseStd);
end

%% ------------------------------------------------------------------
%% 2. Multi-target detection and comparison against ground truth
%% ------------------------------------------------------------------
peaks = find_rdm_peaks(RDM_dB, rangeAxis, velAxis, 40, 6, 2);

fprintf('\n=== Detected peaks ===\n');
for i = 1:numel(peaks)
    fprintf('  Peak %d: range = %7.3f m | velocity = %7.3f m/s | magnitude = %6.1f dB\n', ...
        i, peaks(i).range, peaks(i).vel, peaks(i).mag);
end

fprintf('\n=== Estimated vs. actual (nearest-peak match by range) ===\n');
fprintf('%-10s %10s %10s %12s | %10s %10s %12s\n', ...
    'Target', 'R_true(m)', 'R_est(m)', 'R_err(m)', 'v_true(m/s)', 'v_est(m/s)', 'v_err(m/s)');
compTable = zeros(Ntgt, 6);
for k = 1:Ntgt
    if isempty(peaks)
        warning('No peaks detected above threshold.');
        break;
    end
    [~, bi] = min(abs([peaks.range] - targetsR0(k)));
    Rerr = peaks(bi).range - targetsR0(k);
    Verr = peaks(bi).vel   - targetsV(k);
    compTable(k,:) = [targetsR0(k), peaks(bi).range, Rerr, targetsV(k), peaks(bi).vel, Verr];
    fprintf('%-10d %10.2f %10.3f %12.3f | %10.2f %10.3f %12.3f\n', ...
        k, targetsR0(k), peaks(bi).range, Rerr, targetsV(k), peaks(bi).vel, Verr);
end
fprintf('(Expected |error| <= half a resolution bin: range <= %.3f m, velocity <= %.3f m/s)\n', ...
    rangeRes/2, velRes/2);

%% ------------------------------------------------------------------
%% 3. Parameter sensitivity studies (pure-MATLAB, Monte-Carlo averaged)
%% ------------------------------------------------------------------
nTrials = 8;   % noise realizations averaged per sweep point

% --- 3a. Effect of chirp bandwidth B on RANGE estimation ---
Bsweep = [50e6 75e6 100e6 150e6 200e6 300e6 400e6];
rangeRMSE = zeros(size(Bsweep));
rangeResTheory = c ./ (2*Bsweep);
for i = 1:numel(Bsweep)
    e = zeros(1,nTrials);
    for t = 1:nTrials
        [R,rA,~] = simulate_fmcw_reference(c,fc,Bsweep(i),Tchirp,Fs,Nc,targetsR0(1),targetsV(1),1.0,noiseStd);
        [~,idx] = max(R(:)); [ri,~] = ind2sub(size(R),idx);
        e(t) = rA(ri) - targetsR0(1);
    end
    rangeRMSE(i) = sqrt(mean(e.^2));
end

% --- 3b. Effect of chirp duration Tchirp on VELOCITY estimation ---
% A slow test velocity is used so the whole sweep stays within the
% unambiguous velocity (isolating the resolution effect from aliasing;
% see section 3c for the aliasing study itself).
Tsweep = [5e-6 10e-6 20e-6 40e-6 80e-6 160e-6];
vTestSlow = -5; RTestSlow = 50;
velRMSE = zeros(size(Tsweep));
velResTheory = lambda ./ (2*Nc*Tsweep);
for i = 1:numel(Tsweep)
    e = zeros(1,nTrials);
    for t = 1:nTrials
        [R,~,vA] = simulate_fmcw_reference(c,fc,B,Tsweep(i),Fs,Nc,RTestSlow,vTestSlow,1.0,noiseStd);
        [~,idx] = max(R(:)); [~,vi] = ind2sub(size(R),idx);
        e(t) = vA(vi) - vTestSlow;
    end
    velRMSE(i) = sqrt(mean(e.^2));
end

% --- 3c. Effect of target velocity on Doppler estimation (ALIASING) ---
vSweepTrue = -70:5:70;
vSweepEst  = zeros(size(vSweepTrue));
for i = 1:numel(vSweepTrue)
    [R,~,vA] = simulate_fmcw_reference(c,fc,B,Tchirp,Fs,Nc,50,vSweepTrue(i),1.0,0.02);
    [~,idx] = max(R(:)); [~,vi] = ind2sub(size(R),idx);
    vSweepEst(i) = vA(vi);
end

%% ------------------------------------------------------------------
%% 4. Publication-quality plots
%% ------------------------------------------------------------------
set(groot, 'defaultAxesFontSize', 11, 'defaultLineLineWidth', 1.6, ...
    'defaultAxesFontName', 'Helvetica');

% --- Figure 1: Range-Doppler Map + cuts ---
fig1 = figure('Color','w','Position',[80 80 1000 650]);
tl = tiledlayout(fig1, 2, 2, 'TileSpacing','compact', 'Padding','compact');

nexttile(tl, [1 2]);
imagesc(velAxis, rangeAxis, RDM_dB); axis xy;
xlabel('Radial velocity (m/s)'); ylabel('Range (m)');
title('Range-Doppler Map (dB)');
colormap(gca, parula); cb = colorbar; cb.Label.String = 'Magnitude (dB)';
hold on;
plot(targetsV, targetsR0, 'rx', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName','True target');
if ~isempty(peaks)
    plot([peaks.vel], [peaks.range], 'w+', 'MarkerSize', 10, 'LineWidth', 1.5, 'DisplayName','Detected peak');
end
legend('Location','best'); hold off; grid on;

nexttile(tl);
[~, vIdxZero] = min(abs(velAxis - targetsV(1)));
plot(rangeAxis, RDM_dB(:, vIdxZero));
xlabel('Range (m)'); ylabel('Magnitude (dB)');
title(sprintf('Range profile @ v \\approx %.1f m/s', velAxis(vIdxZero)));
grid on; xlim([0 max(rangeAxis)]);

nexttile(tl);
[~, rIdxT1] = min(abs(rangeAxis - targetsR0(1)));
plot(velAxis, RDM_dB(rIdxT1, :));
xlabel('Velocity (m/s)'); ylabel('Magnitude (dB)');
title(sprintf('Doppler profile @ R \\approx %.1f m', rangeAxis(rIdxT1)));
grid on;

sgtitle(fig1, 'FMCW Radar - Range-Doppler Processing Result');

% --- Figure 2: Bandwidth sweep ---
fig2 = figure('Color','w','Position',[80 80 650 480]);
plot(Bsweep/1e6, rangeRMSE, 'o-', 'DisplayName','Simulated RMS range error'); hold on;
plot(Bsweep/1e6, rangeResTheory, '--', 'DisplayName','Theoretical resolution  c/(2B)');
xlabel('Chirp bandwidth B (MHz)'); ylabel('Range error (m)');
title('Effect of Chirp Bandwidth on Range Accuracy');
legend('Location','best'); grid on;

% --- Figure 3: Chirp duration sweep ---
fig3 = figure('Color','w','Position',[80 80 650 480]);
plot(Tsweep*1e6, velRMSE, 'o-', 'DisplayName','Simulated RMS velocity error'); hold on;
plot(Tsweep*1e6, velResTheory, '--', 'DisplayName','Theoretical resolution  \\lambda/(2 N_c T_{chirp})');
xlabel('Chirp duration T_{chirp} (\\mus)'); ylabel('Velocity error (m/s)');
title('Effect of Chirp Duration on Velocity Accuracy');
legend('Location','best'); grid on; set(gca,'YScale','log');

% --- Figure 4: Velocity sweep / Doppler aliasing ---
fig4 = figure('Color','w','Position',[80 80 650 480]);
plot(vSweepTrue, vSweepTrue, 'k:', 'DisplayName','Ideal (no aliasing)'); hold on;
plot(vSweepTrue, vSweepEst, 'o-', 'DisplayName','Estimated velocity');
xline(velMaxUnamb, 'r--', 'DisplayName','\\pm unambiguous velocity');
xline(-velMaxUnamb, 'r--', 'HandleVisibility','off');
xlabel('True target velocity (m/s)'); ylabel('Estimated velocity (m/s)');
title(sprintf('Doppler (Velocity) Aliasing  (T_{chirp} = %.0f \\mus, unambiguous = \\pm%.1f m/s)', ...
    Tchirp*1e6, velMaxUnamb));
legend('Location','best'); grid on; axis equal;

fprintf('\nAll figures generated. Close them or save with exportgraphics() as needed.\n');

%% ------------------------------------------------------------------
%% Local functions (must follow all script commands in a .m script)
%% ------------------------------------------------------------------
function [RDM_dB, rangeAxis, velAxis] = simulate_fmcw_reference(c, fc, B, Tchirp, Fs, Nc, R0, V, Amp, noiseStd)
% Vectorized, pure-MATLAB implementation of EXACTLY the same physics
% as the Simulink model's Transmitter + Target_Channel + Receiver +
% Signal_Processing chain (closed-form per-chirp evaluation instead of
% the persistent-buffer / sample-by-sample style used inside the
% MATLAB Function blocks). Used here for fast Monte-Carlo sweeps and
% as a standalone fallback if the .slx isn't available.
Ns = round(Tchirp*Fs);
K  = B/Tchirp;
tm = (0:Ns-1)'/Fs;              % fast time [Ns x 1]
n  = 0:Nc-1;                     % chirp index [1 x Nc]
txPhase = 2*pi*(fc*tm + 0.5*K*tm.^2);

sIF = complex(zeros(Ns, Nc));
Ntgt = numel(R0);
for k = 1:Ntgt
    Rn   = R0(k) + V(k).*n.*Tchirp;   % stop-and-hop range per chirp
    tau  = 2*Rn/c;
    tdel = tm - tau;
    rxPhase = 2*pi*(fc.*tdel + 0.5*K.*tdel.^2);
    rx = Amp(k)*exp(1i*rxPhase);
    sIF = sIF + rx .* exp(-1i*txPhase);   % dechirp (conjugate mix)
end
sIF = sIF + noiseStd*(randn(Ns,Nc) + 1i*randn(Ns,Nc));

wR = (0.5 - 0.5*cos(2*pi*(0:Ns-1)/(Ns-1)))';
Xr = fft(sIF .* wR, [], 1);              % Range FFT
wD = 0.5 - 0.5*cos(2*pi*(0:Nc-1)/(Nc-1));
Rd = fft(Xr .* wD, [], 2);               % Doppler FFT
Rd = fftshift(Rd, 1);
Rd = fftshift(Rd, 2);
RDM_dB_full = 20*log10(abs(Rd) + 1e-12);

m = (0:Ns-1) - floor(Ns/2);
fRange = m*(Fs/Ns);
rangeAxisFull = -fRange*c*Tchirp/(2*B);  % sign per dechirp derivation

% Sort ascending and keep only physical non-negative ranges (R >= 0)
[rangeAxisSorted, sortIdx] = sort(rangeAxisFull, 'ascend');
RDM_sorted = RDM_dB_full(sortIdx, :);
posMask = rangeAxisSorted >= 0;
rangeAxis = rangeAxisSorted(posMask);
RDM_dB = RDM_sorted(posMask, :);

p = (0:Nc-1) - floor(Nc/2);
fDopp = p/(Nc*Tchirp);
velAxis = -fDopp*(c/fc)/2;               % sign per dechirp derivation
end

function peaks = find_rdm_peaks(RDM_dB, rangeAxis, velAxis, dropBelowMaxDB, sepR, sepV)
% Simple local-maximum multi-peak detector: a bin qualifies if it is
% the maximum within its own (2*sepR+1) x (2*sepV+1) neighborhood AND
% is within dropBelowMaxDB of the single strongest peak in the map.
% This is a didactic stand-in for a full CFAR detector (see the
% assumptions/limitations notes in FMCW_Radar_Explanation.md).
thresh = max(RDM_dB(:)) - dropBelowMaxDB;
[Ns, Nc] = size(RDM_dB);
cand = find(RDM_dB > thresh);
[ri, ci] = ind2sub([Ns Nc], cand);

isLocalMax = false(size(ri));
for ii = 1:numel(ri)
    r0 = max(1, ri(ii)-sepR); r1 = min(Ns, ri(ii)+sepR);
    c0 = max(1, ci(ii)-sepV); c1 = min(Nc, ci(ii)+sepV);
    neigh = RDM_dB(r0:r1, c0:c1);
    isLocalMax(ii) = RDM_dB(ri(ii), ci(ii)) >= max(neigh(:));
end
ri = ri(isLocalMax); ci = ci(isLocalMax);

mags = RDM_dB(sub2ind([Ns Nc], ri, ci));
[~, order] = sort(mags, 'descend');
ri = ri(order); ci = ci(order);

peaks = struct('range', {}, 'vel', {}, 'mag', {});
claimed = false(Ns, Nc);
for ii = 1:numel(ri)
    if claimed(ri(ii), ci(ii))
        continue;
    end
    peaks(end+1).range = rangeAxis(ri(ii)); %#ok<AGROW>
    peaks(end).vel      = velAxis(ci(ii));
    peaks(end).mag       = RDM_dB(ri(ii), ci(ii));
    r0 = max(1, ri(ii)-sepR); r1 = min(Ns, ri(ii)+sepR);
    c0 = max(1, ci(ii)-sepV); c1 = min(Nc, ci(ii)+sepV);
    claimed(r0:r1, c0:c1) = true;
end
end
