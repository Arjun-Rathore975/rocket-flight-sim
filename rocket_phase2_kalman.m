%% ROCKET FLIGHT SIM — PHASE 2: simulated sensors + Kalman filter
% 1. Takes the "true" flight from Phase 1c (+ 2 s on the pad, + 3 s after apogee)
% 2. Fakes what real sensors would read: a noisy, biased accelerometer (100 Hz)
%    and a noisy barometer (50 Hz)
% 3. Runs a Kalman filter that fuses both to estimate altitude and velocity
% 4. Detects launch and apogee the way a flight computer would, and compares
%    against a barometer-only approach
%
% Needs in the same folder: rocket_sim_phase1c.m, AeroTech_H128W.eng, or_sim2.csv

run('rocket_sim_phase1c');      % creates the true ascent: t, h, v, rocket, motor, CdTab
close all; clc;
rng(1);                          % same random noise every run

g     = 9.80665;
dt    = 0.01;                    % 100 Hz flight computer loop
tPad  = 2;                       % s sitting on the pad before ignition
tDesc = 3;                       % s of descent simulated after apogee

%% ---- 1. True trajectory: pad + ascent + descent ----
optsD = odeset('RelTol',1e-8, 'AbsTol',1e-8, 'MaxStep',0.01);
[tD, xD] = ode45(@(tt,xx) descent(tt,xx,rocket,CdTab), [0 tDesc], [h(end); 0], optsD);

tAll = [0; t + tPad; t(end) + tPad + tD(2:end)];
hAll = [0; h;        xD(2:end,1)];
vAll = [0; v;        xD(2:end,2)];
[tAll, iu] = unique(tAll); hAll = hAll(iu); vAll = vAll(iu);

tk = (0:dt:tAll(end))';          % flight computer time steps
N  = numel(tk);
hT = interp1(tAll, hAll, tk);    % true altitude
vT = interp1(tAll, vAll, tk);    % true velocity
aT = gradient(vT, dt);           % true acceleration

%% ---- 2. Fake sensors ----
% Accelerometer: measures "specific force" = a + g, so it reads +1 g sitting still.
% Needs to be a high-g part (e.g. ADXL375, ±200 g): this flight peaks at ~43 g.
acc.sigma = 0.5;                 % m/s^2 random noise
acc.bias  = 0.3;                 % m/s^2 constant offset the filter doesn't know about
accR = aT + g + acc.bias + acc.sigma*randn(N,1);

% Barometer: altitude from air pressure, noisy, sampled at 50 Hz
baro.sigma = 1.5;                % m
baro.every = 2;                  % every 2nd step = 50 Hz
hasBaro = mod((0:N-1)', baro.every) == 0;
hB = nan(N,1);
hB(hasBaro) = hT(hasBaro) + baro.sigma*randn(nnz(hasBaro),1);

%% ---- 3. Pad calibration (rocket sitting still before launch) ----
onPad   = tk < tPad - 0.2;
biasEst = mean(accR(onPad)) - g;               % whatever isn't 1 g is bias
h0      = mean(hB(onPad & hasBaro), 'omitnan'); % zero the barometer at the pad
hBz     = hB - h0;

%% ---- 4. Kalman filter ----
% State x = [altitude; velocity]
% Predict: use the accelerometer to push the state forward (every 10 ms)
% Update:  correct with the barometer whenever a reading arrives (every 20 ms)
F = [1 dt; 0 1];
B = [dt^2/2; dt];
H = [1 0];
Q = B*B' * 1.0^2;                % how much we distrust the accelerometer-driven prediction
R = baro.sigma^2;                % how much we distrust the barometer

xk = [0; 0];
P  = diag([1 0.1]);
X  = zeros(N,2); Psd = zeros(N,2);

for k = 1:N
    if k > 1                                    % PREDICT
        u  = accR(k) - biasEst - g;             % corrected acceleration
        xk = F*xk + B*u;
        P  = F*P*F' + Q;
    end
    if hasBaro(k)                               % UPDATE
        y  = hBz(k) - H*xk;                     % surprise: baro vs prediction
        S  = H*P*H' + R;
        K  = P*H' / S;                          % Kalman gain: how much to trust the baro
        xk = xk + K*y;
        P  = (eye(2) - K*H) * P;
    end
    X(k,:) = xk';  Psd(k,:) = sqrt(diag(P))';
end
hK = X(:,1);  vK = X(:,2);

%% ---- 5. Event detection (what the flight computer would actually do) ----
iLaunch = firstRun(accR - g > 3*g, 5);                    % > 3 g for 50 ms
armed   = false(N,1);
if ~isnan(iLaunch)
    armed = tk > tk(iLaunch) + motor.t_burn + 0.5;        % ignore apogee checks during the burn
end

iApoK = firstRun(armed & vK < 0, 5);                      % Kalman: velocity negative for 50 ms

hFill = hBz; hFill(~hasBaro) = -inf;                      % Baro-only: 10 m below the highest reading
iApoB = firstRun(armed & hasBaro & (hBz < cummax(hFill) - 10), 1);

[~, iTrue] = max(hT);

%% ---- 6. Results ----
inFlight = tk >= tPad;
rmsE = @(e) sqrt(mean(e.^2, 'omitnan'));

vBd = nan(N,1); ib = find(hasBaro);
vBd(ib) = gradient(hBz(ib), dt*baro.every);               % velocity by differentiating the baro

fprintf('Accelerometer bias: true %.2f m/s^2, estimated on the pad %.2f m/s^2\n', acc.bias, biasEst);
fprintf('Launch detected at t = %.2f s (ignition at %.2f s)\n\n', tk(iLaunch), tPad);

fprintf('%-24s %14s %14s\n', 'During flight', 'Raw sensor', 'Kalman');
fprintf('%-24s %12.2f m %12.2f m\n',     'RMS altitude error', rmsE(hBz(inFlight)-hT(inFlight)), rmsE(hK(inFlight)-hT(inFlight)));
fprintf('%-24s %10.2f m/s %10.2f m/s\n', 'RMS velocity error', rmsE(vBd(inFlight)-vT(inFlight)), rmsE(vK(inFlight)-vT(inFlight)));

fprintf('\nTrue apogee:        %.1f m at t = %.2f s\n', hT(iTrue), tk(iTrue));
report('Kalman', iApoK, tk, hK, iTrue);
report('Baro-only', iApoB, tk, hBz, iTrue);

%% ---- 7. Plots ----
grey = [0.7 0.7 0.7];
figure('Name','Phase 2 — sensors + Kalman filter','Color','w');

subplot(2,2,1);
plot(tk, hBz, '.', 'Color', grey, 'MarkerSize', 4); hold on;
plot(tk, hT, 'k', 'LineWidth', 1.5); plot(tk, hK, 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude');
legend('Barometer', 'Truth', 'Kalman', 'Location', 'northwest');

subplot(2,2,2);
plot(tk, vBd, '.', 'Color', grey, 'MarkerSize', 4); hold on;
plot(tk, vT, 'k', 'LineWidth', 1.5); plot(tk, vK, 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Velocity (m/s)'); ylim([-100 350]);
title('Velocity'); legend('Differentiated baro', 'Truth', 'Kalman');

subplot(2,2,3);
plot(tk, hBz - hT, '.', 'Color', grey, 'MarkerSize', 4); hold on;
plot(tk, hK - hT, 'LineWidth', 1.5);
plot(tk, 2*Psd(:,1), 'r--', tk, -2*Psd(:,1), 'r--');
grid on; xlabel('Time (s)'); ylabel('Error (m)'); ylim([-6 6]);
title('Altitude error'); legend('Barometer', 'Kalman', 'Filter ±2\sigma');

subplot(2,2,4);
win = tk > tk(iTrue) - 1.5 & tk < tk(iTrue) + 2.5;
plot(tk(win), vT(win), 'k', 'LineWidth', 1.5); hold on;
plot(tk(win), vK(win), 'LineWidth', 1.5); yline(0, ':');
xline(tk(iTrue), 'k--', 'True apogee');
if ~isnan(iApoK), xline(tk(iApoK), 'b--', 'Kalman'); end
if ~isnan(iApoB), xline(tk(iApoB), 'r--', 'Baro-only'); end
grid on; xlabel('Time (s)'); ylabel('Velocity (m/s)'); title('Apogee detection (zoomed)');

sgtitle('Phase 2: accelerometer + barometer fused with a Kalman filter');

%% ======================= LOCAL FUNCTIONS =======================

function dx = descent(~, x, rocket, CdTab)
    % Falling after apogee: no thrust, drag opposes motion (no parachute)
    g = 9.80665;
    [rho, a_snd] = atmos(x(1));
    M  = min(max(abs(x(2))/a_snd, CdTab.coast.M(1)), CdTab.coast.M(end));
    Cd = interp1(CdTab.coast.M, CdTab.coast.Cd, M);
    D  = 0.5 * rho * x(2)^2 * Cd * rocket.A;
    dx = [x(2); -g - sign(x(2))*D/rocket.m_dry];
end

function [rho, a_snd] = atmos(h)
    T0 = 288.15; L = 0.0065; p0 = 101325; R = 287.05; g = 9.80665;
    h  = max(h, 0);
    Tk = T0 - L*h;
    p  = p0 * (Tk/T0)^(g/(R*L));
    rho   = p / (R*Tk);
    a_snd = sqrt(1.4 * R * Tk);
end

function idx = firstRun(c, n)
    % First index where condition c has been true for n samples in a row
    cnt = 0; idx = NaN;
    for i = 1:numel(c)
        if c(i), cnt = cnt + 1; else, cnt = 0; end
        if cnt >= n, idx = i; return; end
    end
end

function report(name, idx, tk, hEst, iTrue)
    if isnan(idx)
        fprintf('%-19s did not detect apogee\n', [name ':']);
    else
        fprintf('%-19s t = %.2f s (%.2f s after true apogee), altitude estimate %.1f m\n', ...
            [name ' detected:'], tk(idx), tk(idx) - tk(iTrue), hEst(idx));
    end
end
