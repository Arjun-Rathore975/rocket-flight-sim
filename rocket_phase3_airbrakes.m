%% ROCKET FLIGHT SIM — PHASE 3: airbrakes + Monte Carlo
% Closed-loop flight: the true rocket, fake sensors, the protected Kalman filter
% (Phase 2b) and an airbrake controller all run together, step by step.
%
% Airbrake controller (runs on the flight computer at 100 Hz, only after burnout):
%   1. Predict apogee from the Kalman estimate, assuming the brakes stay closed
%   2. Open the brakes in proportion to how far the prediction is above target
%   3. A servo speed limit stops the flaps from moving instantly
%
% Monte Carlo: fly hundreds of flights with random motor impulse, mass, drag
% and sensor errors, with and without airbrakes, and compare how close each
% lands to the target apogee.
%
% Needs in the same folder: AeroTech_H128W.eng, or_sim2.csv

clear; clc; close all;

target = 750;          % m, target apogee (rocket is designed to overshoot it; brakes trim it down)
nMC    = 200;          % number of Monte Carlo flights

%% ---- Constants and tables ----
[C.mt, C.mT, C.mProp] = readEng('AeroTech_H128W.eng');
C.A       = pi*(0.054/2)^2;
C.mDryNom = 0.345;                     % what the flight computer believes the dry mass is

OR = readOR('or_sim2.csv');
[~, iA] = max(OR.h);
asc  = (1:numel(OR.t))' <= iA & OR.M > 0.05 & ~isnan(OR.Cd);
tabB = makeTable(OR.M(asc & OR.t <= C.mt(end)), OR.Cd(asc & OR.t <= C.mt(end)));
tabC = makeTable(OR.M(asc & OR.t >  C.mt(end)), OR.Cd(asc & OR.t >  C.mt(end)));

C.dM = 0.001; Mg = (0:C.dM:1.5)';      % fast Cd lookup on an even Mach grid
C.CdBurn  = interp1(tabB.M, tabB.Cd, min(max(Mg, tabB.M(1)), tabB.M(end)));
C.CdCoast = interp1(tabC.M, tabC.Cd, min(max(Mg, tabC.M(1)), tabC.M(end)));
C.CdPred  = interp1(tabC.M, tabC.Cd, min(max(0.3, tabC.M(1)), tabC.M(end)));  % Cd the predictor assumes

C.dtS = 0.002; C.nSub = 5;             % physics at 500 Hz, flight computer at 100 Hz
C.nS  = round(20 / C.dtS);             % up to 20 s of flight

C.accSigma  = 0.5;                     % accelerometer noise, m/s^2
C.baroSigma = 1.5;                     % barometer noise, m
C.glAmp = 40; C.glM0 = 0.85; C.glW = 0.1;   % transonic baro glitch (illustrative, as in Phase 2b)

C.CdA_ab = 0.0015;                     % m^2 extra drag area, fully open (about doubles the rocket's drag)
C.rate   = 5;                          % servo speed: fully open in 0.2 s
C.Kp     = 1/20;                       % fully open when predicting 20 m or more over target

%% ---- Nominal flight (no random variation) ----
p0 = struct('seed', 1, 'm_dry', 0.345, 'CdScale', 1, 'thrustScale', 1, 'accBias', 0.3, 'accBiasEst', 0.29);
ex0 = flyOnce(p0, C, false, target);
ex1 = flyOnce(p0, C, true,  target);
fprintf('Nominal flight: no airbrakes %.1f m, with airbrakes %.1f m (target %d m)\n', ex0.apogee, ex1.apogee, target);
fprintf('(Phase 1c gave 825.2 m without airbrakes, so the step-by-step physics agrees)\n\n');

%% ---- Monte Carlo ----
rng(0);
p = repmat(p0, nMC, 1);
for r = 1:nMC
    p(r).seed        = r;
    p(r).m_dry       = 0.345 * (1 + 0.03*randn);   % ±3% mass (build tolerance)
    p(r).CdScale     = 1 + 0.05*randn;             % ±5% drag (paint, fin alignment)
    p(r).thrustScale = 1 + 0.03*randn;             % ±3% motor impulse (motor-to-motor variation)
    p(r).accBias     = 0.3*randn;                  % accelerometer bias
    p(r).accBiasEst  = p(r).accBias + 0.03*randn;  % pad calibration isn't perfect
end

apoNo = zeros(nMC,1); apoAB = zeros(nMC,1);
fprintf('Running %d Monte Carlo flights (x2)...\n', nMC);
for r = 1:nMC
    apoNo(r) = flyOnce(p(r), C, false, target).apogee;
    apoAB(r) = flyOnce(p(r), C, true,  target).apogee;
    if mod(r, 50) == 0, fprintf('  %d / %d\n', r, nMC); end
end

eNo = apoNo - target; eAB = apoAB - target;
fprintf('\n%-26s %14s %14s\n', '', 'No airbrakes', 'Airbrakes');
fprintf('%-26s %12.1f m %12.1f m\n', 'Mean apogee',            mean(apoNo), mean(apoAB));
fprintf('%-26s %12.1f m %12.1f m\n', 'Spread (1 std)',         std(apoNo),  std(apoAB));
fprintf('%-26s %12.1f m %12.1f m\n', 'Mean error vs target',   mean(eNo),   mean(eAB));
fprintf('%-26s %12.1f m %12.1f m\n', 'Worst error vs target',  max(abs(eNo)), max(abs(eAB)));
fprintf('%-26s %13.0f%% %13.0f%%\n', 'Within ±10 m of target', 100*mean(abs(eNo) <= 10), 100*mean(abs(eAB) <= 10));
fprintf('\nFlights that undershot the target even with brakes closed: %d\n', nnz(apoNo < target));

%% ---- Plots ----
Hn = ex0.hist; Ha = ex1.hist;
figure('Name','Phase 3 — airbrakes + Monte Carlo','Color','w');

subplot(2,2,1);
plot(Hn(:,1), Hn(:,2), 'LineWidth', 1.5); hold on;
plot(Ha(:,1), Ha(:,2), 'LineWidth', 1.5);
yline(target, 'k--', 'Target');
grid on; xlabel('Time (s)'); ylabel('Altitude (m)'); title('Nominal flight');
legend(sprintf('No airbrakes (%.0f m)', ex0.apogee), sprintf('Airbrakes (%.0f m)', ex1.apogee), '', 'Location', 'southeast');

subplot(2,2,2);
yyaxis left;  plot(Ha(:,1), Ha(:,6), 'LineWidth', 1.5); ylabel('Airbrake opening (0–1)'); ylim([0 1.05]);
yyaxis right; plot(Ha(:,1), Ha(:,7), 'LineWidth', 1.5); ylabel('Predicted apogee (m)');
yline(target, 'k--', 'Target');
grid on; xlabel('Time (s)'); title('Controller: brake opening and apogee prediction');

subplot(2,2,3);
histogram(apoNo, 20); hold on; histogram(apoAB, 20);
xline(target, 'k--', 'Target', 'LineWidth', 1.5);
grid on; xlabel('Apogee (m)'); ylabel('Flights');
title(sprintf('Monte Carlo, %d flights', nMC)); legend('No airbrakes', 'Airbrakes');

subplot(2,2,4);
scatter([p.thrustScale], eNo, 12, 'filled'); hold on;
scatter([p.thrustScale], eAB, 12, 'filled'); yline(0, 'k--');
grid on; xlabel('Motor impulse (1 = nominal)'); ylabel('Apogee − target (m)');
title('Airbrakes cancel out motor variation'); legend('No airbrakes', 'Airbrakes', 'Location', 'northwest');

sgtitle(sprintf('Phase 3: airbrakes to a %d m target — spread %.1f m → %.1f m', target, std(apoNo), std(apoAB)));

%% ======================= LOCAL FUNCTIONS =======================

function out = flyOnce(p, C, useAB, target)
    % One complete flight: true physics at 500 Hz, flight computer at 100 Hz
    g = 9.80665;
    rng(p.seed);                                    % same sensor noise with and without brakes
    dtS = C.dtS; nSub = C.nSub; dtK = dtS*nSub;
    ts = (0:C.nS)' * dtS;
    T  = p.thrustScale * interp1(C.mt, C.mT, ts, 'linear', 0);
    I  = cumtrapz(ts, T);
    m  = p.m_dry + C.mProp * (1 - I/I(end));
    tBurn = C.mt(end);

    F = [1 dtK; 0 1]; B = [dtK^2/2; dtK]; Q = B*B' * 1.0^2; R = C.baroSigma^2;
    xk = [0; 0]; P = diag([1 0.1]);

    h = 0; v = 0; u = 0; uCmd = 0; hPred = NaN; kf = 0;
    Hs = nan(floor(C.nS/nSub), 8);                  % t, h, v, hEst, vEst, brake, hPred, baroUsed

    for i = 1:C.nS
        t = ts(i);

        % --- true physics ---
        [rho, aS] = atmosS(h);
        M   = abs(v) / aS;
        idx = min(round(M/C.dM) + 1, numel(C.CdBurn));
        if t <= tBurn, Cd = C.CdBurn(idx); else, Cd = C.CdCoast(idx); end
        CdA = p.CdScale*Cd*C.A + useAB*u*C.CdA_ab;
        D   = 0.5 * rho * v^2 * CdA;
        a   = (T(i) - sign(v)*D) / m(i) - g;
        if h <= 0 && v <= 0 && a < 0, a = 0; end

        % --- flight computer (100 Hz) ---
        if mod(i, nSub) == 0
            kf = kf + 1;
            accR = a + g + p.accBias + C.accSigma*randn;            % accelerometer reading
            xk = F*xk + B*(accR - p.accBiasEst - g);                 % predict
            P  = F*P*F' + Q;
            used = false;
            if mod(kf, 2) == 0                                       % barometer at 50 Hz
                s  = exp(-((M - C.glM0)/C.glW)^2);
                hb = h + C.glAmp*s + 10*s*randn + C.baroSigma*randn;
                [~, aSe] = atmosS(xk(1));
                y = hb - xk(1); S = P(1,1) + R;
                if abs(xk(2))/aSe < 0.5 && y^2/S < 16                % Mach lockout + gating
                    K  = P(:,1) / S;
                    xk = xk + K*y;
                    P  = P - K*P(1,:);
                    used = true;
                end
            end
            if useAB && t > tBurn + 0.2 && xk(2) > 0                 % airbrake controller
                hPred = predictApogee(xk(1), xk(2), C);
                uCmd  = min(max(C.Kp * (hPred - target), 0), 1);
            else
                uCmd = 0;
            end
            Hs(kf,:) = [t h v xk(1) xk(2) u hPred used];
        end

        % --- servo moves towards the command at limited speed ---
        u = u + max(min(uCmd - u, C.rate*dtS), -C.rate*dtS);

        % --- integrate ---
        v = v + a*dtS;
        h = h + v*dtS;
        if t > tBurn && v < 0, break; end                            % apogee reached
    end
    out.apogee = h;
    out.hist   = Hs(1:kf,:);
end

function hp = predictApogee(h, v, C)
    % Coasting straight up with quadratic drag has an exact solution for the apogee:
    %   h_apogee = h + m/(2k) * ln(1 + k v^2 / (m g)),   k = ½ rho Cd A
    g   = 9.80665;
    rho = atmosS(h);
    k   = 0.5 * rho * C.CdPred * C.A;
    hp  = h + C.mDryNom/(2*k) * log(1 + k*v^2/(C.mDryNom*g));
end

function [rho, a_snd] = atmosS(h)
    h  = max(h, 0);
    Tk = 288.15 - 0.0065*h;
    rho   = 101325 * (Tk/288.15)^5.2559 / (287.05*Tk);
    a_snd = sqrt(1.4 * 287.05 * Tk);
end

function tab = makeTable(M, Cd)
    [tab.M, ~, k] = unique(round(M, 3));
    tab.Cd = accumarray(k, Cd, [], @mean);
end

function OR = readOR(fname)
    L = strtrim(readlines(fname));
    hdr = find(startsWith(L, "# Time"), 1);
    names = strtrim(split(extractAfter(L(hdr), "#"), ","));
    rows = L(~startsWith(L, "#") & L ~= "");
    D = str2double(split(rows, ","));
    D = D(~isnan(D(:,1)), :);
    col = @(key) find(startsWith(names, key), 1);
    OR.t  = D(:, col("Time"));
    OR.h  = D(:, col("Altitude ("));
    OR.v  = D(:, col("Vertical velocity"));
    OR.M  = D(:, col("Mach number"));
    OR.Cd = D(:, col("Drag coefficient"));
end

function [t, T, m_prop] = readEng(filename)
    lines = strtrim(readlines(filename));
    lines = lines(lines ~= "" & ~startsWith(lines, ";"));
    header = split(lines(1));
    m_prop = str2double(header(5));
    data = str2double(split(lines(2:end)));
    data = data(all(~isnan(data),2), :);
    t = [0; data(:,1)]';  T = [0; data(:,2)]';
    [t, iu] = unique(t); T = T(iu);
end
