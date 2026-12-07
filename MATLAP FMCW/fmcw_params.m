%% fmcw_params.m
% ------------------------------------------------------------------
% Central parameter definition for the FMCW Radar.
%
% IMPORTANT - two classes of parameters (read this before editing):
%   "Tunable"    parameters (fc, B, Tchirp, c, target table, noiseStd)
%                
%   "Structural" parameters (Fs, Nc, and the derived Ns) fix the
%
% All quantities are SI units (meters, seconds, Hz, m/s) unless noted.
% ------------------------------------------------------------------

%% Physical constants
c  = 3e8;              % Speed of light [m/s]

%% Radar waveform parameters
fc      = 77e9;         % Carrier / RF frequency [Hz]  (automotive FMCW band)
B       = 150e6;        % Chirp (sweep) bandwidth [Hz]                 (tunable)
Tchirp  = 20e-6;        % Chirp duration [s]                            (tunable)
Fs      = 20e6;         % Fast-time sample rate [Hz]                (STRUCTURAL)
Nc      = 128;          % Chirps per Coherent Processing Interval   (STRUCTURAL)

Ns = round(Tchirp*Fs);         % Samples per chirp (fast-time samples)  (STRUCTURAL, derived)
Ts = 1/Fs;                     % Sample period [s]
K  = B/Tchirp;                  % Chirp rate [Hz/s]
lambda = c/fc;                  % Wavelength [m]

%% Derived design limits (printed for reference / validation, not enforced)
rangeRes      = c/(2*B);                 % Range resolution [m]
rangeMaxUnamb = c*Tchirp/2;               % Unambiguous range [m]
velRes        = lambda/(2*Nc*Tchirp);     % Velocity resolution [m/s]
velMaxUnamb   = lambda/(4*Tchirp);        % Unambiguous (+/-) velocity [m/s]

%% Target scenario (stop-and-hop per chirp model)
% Add/remove rows to add/remove targets - the model reads the length
% of these vectors automatically, no other change needed.
% Column order: [R0 (m), v (m/s), Amplitude]
% Sign convention: v > 0  -> target range increasing with time (receding)
%                  v < 0  -> target range decreasing with time (approaching)
targetTable = [ 50  -20   1.0 ;   % Target 1: approaching
                90   15   0.6 ];  % Target 2: receding

targetsR0  = targetTable(:,1).';   % [m]
targetsV   = targetTable(:,2).';   % [m/s]
targetsAmp = targetTable(:,3).';   % [linear amplitude]
Ntgt       = numel(targetsR0);

%% Receiver noise
noiseStd = 0.03;   % Std. dev. of complex AWGN (real & imag parts), relative to Amp=1

%% Simulation timing
StopTime = (Ns*Nc - 1)/Fs;

%% Design summary + automatic aliasing checks
fprintf('--- FMCW radar design summary ---\n');
fprintf('fc = %.3g GHz | B = %.3g MHz | Tchirp = %.3g us | K = %.3g MHz/us\n', ...
    fc/1e9, B/1e6, Tchirp*1e6, K/1e12);
fprintf('Fs = %.3g MHz | Ns = %d samples/chirp | Nc = %d chirps/CPI\n', Fs/1e6, Ns, Nc);
fprintf('Range resolution      : %.3f m\n', rangeRes);
fprintf('Unambiguous range     : %.1f m\n', rangeMaxUnamb);
fprintf('Velocity resolution   : %.3f m/s\n', velRes);
fprintf('Unambiguous velocity  : +/- %.2f m/s\n', velMaxUnamb);
for k = 1:Ntgt
    fb_k = 2*abs(targetsR0(k))*B/(c*Tchirp);
    fprintf('Target %d: R0=%.1f m, v=%+.1f m/s -> beat freq %.3f MHz (Nyquist = %.1f MHz)\n', ...
        k, targetsR0(k), targetsV(k), fb_k/1e6, Fs/2/1e6);
    if fb_k > Fs/2
        warning('fmcw_params:rangeAlias', ...
            'Target %d beat frequency exceeds Fs/2 - it WILL alias in range. Increase Fs or reduce R0.', k);
    end
    if abs(targetsV(k)) > velMaxUnamb
        warning('fmcw_params:velAlias', ...
            'Target %d velocity exceeds the unambiguous velocity +/-%.2f m/s - it WILL alias in Doppler. Reduce Tchirp.', k, velMaxUnamb);
    end
    % stop-and-hop validity check: motion within one chirp should be a
    % small fraction of a range bin
    moveWithinChirp = abs(targetsV(k))*Tchirp;
    if moveWithinChirp > 0.05*rangeRes
        warning('fmcw_params:stopHop', ...
            'Target %d moves %.2g m within one chirp (>5%% of the %.2f m range bin) - the stop-and-hop approximation may be inaccurate for this target.', ...
            k, moveWithinChirp, rangeRes);
    end
end
fprintf('Total CPI duration     : %.3f ms (%d samples)\n', Nc*Tchirp*1e3, Ns*Nc);
fprintf('---------------------------------\n');
