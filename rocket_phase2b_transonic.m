%% ROCKET FLIGHT SIM — PHASE 2b: transonic barometer errors + Mach lockout
% Near Mach 1, shockwaves and airflow around the airframe distort the static
% pressure the barometer sees, so it reports large false altitude jumps.
% This script adds that effect and compares two Kalman filters:
%   NAIVE:     always trusts the barometer (the Phase 2 filter)
%   PROTECTED: Mach lockout (ignores baro while estimated Mach > 0.5)
%              + innovation gating (rejects any baro reading the filter finds implausible)
%
% The glitch model is ILLUSTRATIVE (a smooth bump centred near Mach 0.85),
% not fitted to real flight data. Real errors depend on the airframe and port placement.
%
% Needs in the same folder: rocket_sim_phase1c.m, AeroTech_H128W.eng, or_sim2.csv

run('rocket_sim_phase1c');       % true ascent: t, h, v, rocket, motor, CdTab
close all; clc;
rng(1);

g = 9.80665; dt = 0.01; tPad = 2; tDesc = 3;

%% ---- 1. True trajectory (same as Phase 2) ----
optsD = odeset('RelTol',1e-8, 'AbsTol',1e-8, 'MaxStep',0.01);
[tD, xD] = ode45(@(tt,xx) descent(tt,xx,rocket,CdTab), [0 tDesc], [h(end); 0], optsD);

tAll = [0; t + tPad; t(end) + tPad + tD(2:end)];
hAll = [0; h;        xD(2:end,1)];
vAll = [0; v;        xD(2:end,2)];
[tAll, iu] = unique(tAll); hAll = hAll(iu); vAll = vAll(iu);

tk = (0:dt:tAll(end))';  N = numel(tk);
hT = interp1(tAll, hAll, tk);
vT = interp1(tAll, vAll, tk);
aT = gradient(vT, dt);
[~, aSndT] = atmos(hT);
MT = abs(vT) ./ aSndT;                         % true Mach number

%% ---- 2. Sensors ----
acc.sigma = 0.5; acc.bias = 0.3;
accR = aT + g + acc.bias + acc.sigma*randn(N,1);

baro.sigma = 1.5; baro.every = 2;
hasBaro = mod((0:N-1)', baro.every) == 0;

% Transonic pressure error (illustrative): a bump in reported altitude near Mach 0.85,
% plus extra scatter that grows with it
glitch.amp = 40;  glitch.M0 = 0.85;  glitch.width = 0.1;
shape   = exp(-((MT - glitch.M0) / glitch.width).^2);
baroErr = glitch.amp*shape + 10*shape.*randn(N,1);

hB = nan(N,1);
hB(hasBaro) = hT(hasBaro) + baroErr(hasBaro) + baro.sigma*randn(nnz(hasBaro),1);

%% ---- 3. Pad calibration ----
onPad   = tk < tPad - 0.2;
biasEst = mean(accR(onPad)) - g;
hBz     = hB - mean(hB(onPad & hasBaro), 'omitnan');

%% ---- 4. Two Kalman filters ----
[XN, ~,   usedN] = runKF(accR, hBz, hasBaro, biasEst, dt, baro.sigma, inf, inf);   % naive
[XP, PsP, usedP] = runKF(accR, hBz, hasBaro, biasEst, dt, baro.sigma, 0.5, 4);     % protected

hN = XN(:,1); vN = XN(:,2);
hP = XP(:,1); vP = XP(:,2);
[~, aSndP] = atmos(hP);
MestP = abs(vP) ./ aSndP;                      % what the flight computer thinks the Mach is

%% ---- 5. Event detection ----
iLaunch = firstRun(accR - g > 3*g, 5);
armed   = tk > tk(iLaunch) + motor.t_burn + 0.5;
iApoN   = firstRun(armed & vN < 0, 5);
iApoP   = firstRun(armed & vP < 0, 5);
[~, iTrue] = max(hT);

%% ---- 6. Results ----
fl   = tk >= tPad;
rmsE = @(e) sqrt(mean(e.^2, 'omitnan'));
rejected = fl & hasBaro & ~usedP;

fprintf('Peak barometer error from transonic effects: %.0f m\n', max(abs(baroErr(hasBaro & fl))));
fprintf('Protected filter ignored %d of %d in-flight baro readings (%.1f s of flight)\n\n', ...
    nnz(rejected), nnz(fl & hasBaro), nnz(rejected)*dt*baro.every);

fprintf('%-24s %12s %12s\n', 'During flight', 'Naive KF', 'Protected KF');
fprintf('%-24s %10.2f m %10.2f m\n',   'RMS altitude error', rmsE(hN(fl)-hT(fl)), rmsE(hP(fl)-hT(fl)));
fprintf('%-24s %10.2f m %10.2f m\n',   'Worst altitude error', max(abs(hN(fl)-hT(fl))), max(abs(hP(fl)-hT(fl))));
fprintf('%-24s %8.2f m/s %8.2f m/s\n', 'RMS velocity error', rmsE(vN(fl)-vT(fl)), rmsE(vP(fl)-vT(fl)));
fprintf('%-24s %8.2f m/s %8.2f m/s\n', 'Worst velocity error', max(abs(vN(fl)-vT(fl))), max(abs(vP(fl)-vT(fl))));

fprintf('\nTrue apogee: %.1f m at t = %.2f s\n', hT(iTrue), tk(iTrue));
report('Naive KF', iApoN, tk, hN, iTrue);
report('Protected KF', iApoP, tk, hP, iTrue);

%% ---- 7. Plots ----
grey = [0.7 0.7 0.7];
zoomX = [tPad - 0.3, tPad + 6];
figure('Name','Phase 2b — transonic baro errors','Color','w');

subplot(2,2,1);
plot(tk, hBz, '.', 'Color', grey, 'MarkerSize', 4); hold on;
plot(tk, hT, 'k', 'LineWidth', 1.5);
plot(tk, hN, 'LineWidth', 1.5); plot(tk, hP, 'LineWidth', 1.5);
grid on; xlim(zoomX); xlabel('Time (s)'); ylabel('Altitude (m)');
title('Altitude (first 6 s of flight)'); legend('Barometer', 'Truth', 'Naive KF', 'Protected KF', 'Location', 'northwest');

subplot(2,2,2);
plot(tk, hBz - hT, '.', 'Color', grey, 'MarkerSize', 4); hold on;
plot(tk, hN - hT, 'LineWidth', 1.5); plot(tk, hP - hT, 'LineWidth', 1.5);
plot(tk(rejected), zeros(nnz(rejected),1), 'r|', 'MarkerSize', 6);
grid on; xlim(zoomX); ylim([-20 70]); xlabel('Time (s)'); ylabel('Error (m)');
title('Altitude error'); legend('Barometer', 'Naive KF', 'Protected KF', 'Baro ignored');

subplot(2,2,3);
plot(tk, vT, 'k', 'LineWidth', 1.5); hold on;
plot(tk, vN, 'LineWidth', 1.5); plot(tk, vP, 'LineWidth', 1.5);
grid on; xlim(zoomX); xlabel('Time (s)'); ylabel('Velocity (m/s)');
title('Velocity'); legend('Truth', 'Naive KF', 'Protected KF');

subplot(2,2,4);
plot(tk, MT, 'k', 'LineWidth', 1.5); hold on;
plot(tk, MestP, '--', 'LineWidth', 1.5);
yline(0.5, 'r--', 'Lockout threshold');
plot(tk, shape, ':', 'LineWidth', 1.5);
grid on; xlim(zoomX); xlabel('Time (s)'); ylabel('Mach / glitch strength');
title('Mach number and glitch'); legend('True Mach', 'Estimated Mach', '', 'Glitch strength (0–1)');

sgtitle('Phase 2b: transonic barometer errors vs Mach lockout + gating');

%% ======================= LOCAL FUNCTIONS =======================

function [X, Psd, used] = runKF(accR, hBz, hasBaro, biasEst, dt, sigmaB, lockMach, gate)
    % Kalman filter, state [altitude; velocity], accelerometer as input.
    % lockMach: ignore baro while estimated Mach is above this (inf = never)
    % gate:     reject baro if the surprise is more than 'gate' standard deviations (inf = never)
    g = 9.80665;
    F = [1 dt; 0 1]; B = [dt^2/2; dt]; H = [1 0];
    Q = B*B' * 1.0^2; R = sigmaB^2;
    N = numel(accR);
    xk = [0; 0]; P = diag([1 0.1]);
    X = zeros(N,2); Psd = zeros(N,2); used = false(N,1);
    for k = 1:N
        if k > 1
            u  = accR(k) - biasEst - g;
            xk = F*xk + B*u;
            P  = F*P*F' + Q;
        end
        if hasBaro(k)
            [~, aS] = atmos(xk(1));
            Mest = abs(xk(2)) / aS;
            y = hBz(k) - H*xk;
            S = H*P*H' + R;
            if Mest < lockMach && y^2/S < gate^2
                K  = P*H' / S;
                xk = xk + K*y;
                P  = (eye(2) - K*H) * P;
                used(k) = true;
            end
        end
        X(k,:) = xk'; Psd(k,:) = sqrt(diag(P))';
    end
end

function dx = descent(~, x, rocket, CdTab)
    g = 9.80665;
    [rho, a_snd] = atmos(x(1));
    M  = min(max(abs(x(2))/a_snd, CdTab.coast.M(1)), CdTab.coast.M(end));
    Cd = interp1(CdTab.coast.M, CdTab.coast.Cd, M);
    D  = 0.5 * rho * x(2)^2 * Cd * rocket.A;
    dx = [x(2); -g - sign(x(2))*D/rocket.m_dry];
end

function [rho, a_snd] = atmos(h)
    % ISA troposphere (works on scalars or vectors)
    T0 = 288.15; L = 0.0065; p0 = 101325; R = 287.05; g = 9.80665;
    h  = max(h, 0);
    Tk = T0 - L*h;
    p  = p0 * (Tk/T0).^(g/(R*L));
    rho   = p ./ (R*Tk);
    a_snd = sqrt(1.4 * R * Tk);
end

function idx = firstRun(c, n)
    cnt = 0; idx = NaN;
    for i = 1:numel(c)
        if c(i), cnt = cnt + 1; else, cnt = 0; end
        if cnt >= n, idx = i; return; end
    end
end

function report(name, idx, tk, hEst, iTrue)
    if isnan(idx)
        fprintf('%-14s did not detect apogee\n', [name ':']);
        return
    end
    d = tk(idx) - tk(iTrue);
    if d < 0
        fprintf('%-14s t = %.2f s, %.2f s TOO EARLY (false apogee), altitude estimate %.1f m\n', ...
            [name ':'], tk(idx), -d, hEst(idx));
    else
        fprintf('%-14s t = %.2f s, %.2f s after true apogee, altitude estimate %.1f m\n', ...
            [name ':'], tk(idx), d, hEst(idx));
    end
end
