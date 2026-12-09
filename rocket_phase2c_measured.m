%% ROCKET FLIGHT SIM — PHASE 2c: Kalman filter with MEASURED sensor noise
% Phase 2 used guessed sensor noise. Stage 2 of the hardware build measured the
% real sensors on the bench (BMI088 accelerometer + BMP390 barometer, 50 Hz,
% board flat and still). This script reruns the Phase 2 Kalman filter with
% both sets of numbers, over many random noise seeds, and compares them.
%
% Honest limits of the "measured" case:
%   * Bench noise is a LOWER bound: motor vibration in flight adds a lot more.
%   * The BMI088 saturates above ~16-24 g, so during the boost (~43 g peak) the
%     ADXL375 takes over. It isn't measured yet, so boost keeps the old guess.
%
% Needs in the same folder: rocket_sim_phase1c.m, AeroTech_H128W.eng, or_sim2.csv

run('rocket_sim_phase1c');      % creates the true ascent: t, h, v, rocket, motor, CdTab
close all; clc;

g     = 9.80665;
dt    = 0.01;                    % 100 Hz flight computer loop
tPad  = 2;                       % s on the pad before ignition
tDesc = 3;                       % s of descent after apogee
nMC   = 100;                     % noise seeds per case

%% ---- True trajectory: pad + ascent + descent (same as Phase 2) ----
optsD = odeset('RelTol',1e-8, 'AbsTol',1e-8, 'MaxStep',0.01);
[tD, xD] = ode45(@(tt,xx) descent(tt,xx,rocket,CdTab), [0 tDesc], [h(end); 0], optsD);
tAll = [0; t + tPad; t(end) + tPad + tD(2:end)];
hAll = [0; h;        xD(2:end,1)];
vAll = [0; v;        xD(2:end,2)];
[tAll, iu] = unique(tAll); hAll = hAll(iu); vAll = vAll(iu);

tk = (0:dt:tAll(end))';
hT = interp1(tAll, hAll, tk);
vT = interp1(tAll, vAll, tk);
aT = gradient(vT, dt);
[~, iTrue] = max(hT);

%% ---- The two cases ----
%                 name                         BMI088 noise  bias    boost noise   baro noise
cases(1) = mk('Guessed (Phase 2)',             0.5,          0.3,    0.5,          1.5);
cases(2) = mk('Measured (Stage 2 bench)',      0.012,        0.011,  0.5,          0.17);
% boost noise = accelerometer noise above 15 g, where the ADXL375 is used.
% 0.5 m/s^2 is still a guess there until the ADXL375 arrives and is measured.

%% ---- Monte Carlo ----
R = struct();
for c = 1:numel(cases)
    m = nan(nMC, 6);
    for s = 1:nMC
        rng(s);
        [r, ex] = runOnce(cases(c), tk, hT, vT, aT, g, dt, tPad, motor, iTrue);
        m(s,:) = [r.rmsH r.rmsV r.delayK r.apoErrK r.delayB r.biasErr];
        if s == 1, R(c).ex = ex; end
    end
    R(c).m = m;
end

%% ---- Results table ----
fprintf('PHASE 2c: Kalman filter, guessed vs measured sensor noise (%d seeds each)\n\n', nMC);
fprintf('%-38s %26s %26s\n', '', cases(1).name, cases(2).name);
row('RMS altitude error, Kalman (m)',          R, 1, '%.3f');
row('RMS velocity error, Kalman (m/s)',        R, 2, '%.3f');
row('Apogee detected after true apogee (s)',   R, 3, '%.3f');
row('Altitude estimate error at apogee (m)',   R, 4, '%.3f');
row('Baro-only detection delay (s)',           R, 5, '%.3f');
row('Pad bias estimate error (m/s^2)',         R, 6, '%.4f');
fprintf('\n(mean ± std over seeds)\n');

% Where is the remaining error coming from?
eB = R(2).ex;  boost = eB.boost;
fprintf('\nMeasured case, one run: velocity RMS during boost %.3f m/s, during coast %.3f m/s\n', ...
    sqrt(mean(eB.eV(boost).^2)), sqrt(mean(eB.eV(eB.inFlight & ~boost).^2)));
fprintf('-> with the measured BMI088, the unmeasured high-g (ADXL375) phase dominates the error.\n');

%% ---- Plots (saved straight to PNG: MATLAB Online figures can hang) ----
f = figure('Visible','off', 'Color','w', 'Position',[100 100 1200 420]);
cols = lines(2);

subplot(1,3,1); hold on;
for c = 1:2, plot(tk, R(c).ex.eH, 'Color', cols(c,:), 'LineWidth', 1.2); end
grid on; xlabel('Time (s)'); ylabel('Altitude error (m)'); ylim([-3 3]);
title('Kalman altitude error (one run)'); legend({cases.name}, 'Location','southoutside');

subplot(1,3,2); hold on;
for c = 1:2, plot(tk, R(c).ex.eV, 'Color', cols(c,:), 'LineWidth', 1.2); end
grid on; xlabel('Time (s)'); ylabel('Velocity error (m/s)'); ylim([-3 3]);
title('Kalman velocity error (one run)'); legend({cases.name}, 'Location','southoutside');

subplot(1,3,3); hold on;
edges = 0:0.01:0.3;
for c = 1:2
    histogram(R(c).m(:,3), edges, 'FaceColor', cols(c,:), 'FaceAlpha', 0.6);
end
grid on; xlabel('Detected after true apogee (s)'); ylabel('Runs');
title(sprintf('Apogee detection delay (%d runs)', nMC)); legend({cases.name}, 'Location','southoutside');

sgtitle('Phase 2c: same Kalman filter, guessed vs hardware-measured sensor noise');
exportgraphics(f, 'phase2c.png', 'Resolution', 200);
fprintf('\nSaved phase2c.png\n');

%% ======================= LOCAL FUNCTIONS =======================

function c = mk(name, accSig, accBias, boostSig, baroSig)
    c = struct('name', name, 'accSig', accSig, 'accBias', accBias, ...
               'boostSig', boostSig, 'baroSig', baroSig);
end

function [r, ex] = runOnce(c, tk, hT, vT, aT, g, dt, tPad, motor, iTrue)
    N = numel(tk);

    % Accelerometer: BMI088 below 15 g, ADXL375 above (BMI088 saturates)
    boost = abs(aT + g) > 15*g;
    sig = c.accSig * ones(N,1);  sig(boost) = c.boostSig;
    accR = aT + g + c.accBias + sig .* randn(N,1);

    % Barometer at 50 Hz
    hasBaro = mod((0:N-1)', 2) == 0;
    hB = nan(N,1);
    hB(hasBaro) = hT(hasBaro) + c.baroSig*randn(nnz(hasBaro),1);

    % Pad calibration
    onPad   = tk < tPad - 0.2;
    biasEst = mean(accR(onPad)) - g;
    hBz     = hB - mean(hB(onPad & hasBaro), 'omitnan');

    % Kalman filter (same structure as Phase 2; Q = 2x accelerometer noise,
    % which reproduces Phase 2's Q exactly for the guessed case)
    F = [1 dt; 0 1];  B = [dt^2/2; dt];  H = [1 0];
    Rb = c.baroSig^2;
    xk = [0; 0];  P = diag([1 0.1]);  X = zeros(N,2);
    for k = 1:N
        if k > 1
            xk = F*xk + B*(accR(k) - biasEst - g);
            P  = F*P*F' + B*B'*(2*sig(k))^2;
        end
        if hasBaro(k)
            S  = H*P*H' + Rb;  K = P*H'/S;
            xk = xk + K*(hBz(k) - H*xk);
            P  = (eye(2) - K*H)*P;
        end
        X(k,:) = xk';
    end
    hK = X(:,1);  vK = X(:,2);

    % Events (same rules as Phase 2)
    iLaunch = firstRun(accR - g > 3*g, 5);
    armed = false(N,1);
    if ~isnan(iLaunch), armed = tk > tk(iLaunch) + motor.t_burn + 0.5; end
    iApoK = firstRun(armed & vK < 0, 5);
    hFill = hBz; hFill(~hasBaro) = -inf;
    iApoB = firstRun(armed & hasBaro & (hBz < cummax(hFill) - 10), 1);

    inFlight = tk >= tPad;
    eH = hK - hT;  eV = vK - vT;
    r.rmsH    = sqrt(mean(eH(inFlight).^2));
    r.rmsV    = sqrt(mean(eV(inFlight).^2));
    r.delayK = NaN; r.apoErrK = NaN; r.delayB = NaN;      % NaN = not detected
    if ~isnan(iApoK), r.delayK = tk(iApoK) - tk(iTrue); r.apoErrK = hK(iApoK) - hT(iTrue); end
    if ~isnan(iApoB), r.delayB = tk(iApoB) - tk(iTrue); end
    r.biasErr = biasEst - c.accBias;

    ex = struct('eH', eH, 'eV', eV, 'boost', boost, 'inFlight', inFlight);
end

function row(label, R, j, fmt)
    s = cell(1,2);
    for c = 1:2
        x = R(c).m(:,j);
        s{c} = sprintf([fmt ' ± ' fmt], mean(x,'omitnan'), std(x,'omitnan'));
    end
    fprintf('%-38s %26s %26s\n', label, s{1}, s{2});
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
    T0 = 288.15; L = 0.0065; p0 = 101325; R = 287.05; g = 9.80665;
    h  = max(h, 0);
    Tk = T0 - L*h;
    p  = p0 * (Tk/T0)^(g/(R*L));
    rho   = p / (R*Tk);
    a_snd = sqrt(1.4 * R * Tk);
end

function idx = firstRun(c, n)
    cnt = 0; idx = NaN;
    for i = 1:numel(c)
        if c(i), cnt = cnt + 1; else, cnt = 0; end
        if cnt >= n, idx = i; return; end
    end
end
