%% ROCKET FLIGHT SIM — PHASE 3b: airbrakes limited by dynamic pressure
% Phase 3's controller opened the brakes fully right after burnout, at ~Mach 0.9.
% The air load on the flaps there is huge:  F = q * CdA_ab * opening,  q = ½ rho v²
% Real systems cap how far the brakes open so the flap load never exceeds what
% the flaps, hinges and servo can take.
%
% Here the flight computer estimates q from its Kalman filter and limits the opening:
%     max opening = min(1, F_max / (q_est * CdA_ab))
% so the brakes open gradually as the rocket slows down.
%
% Compares three cases over the same Monte Carlo flights:
%   no airbrakes  |  airbrakes, no load limit (Phase 3)  |  airbrakes, load-limited (Phase 3b)
%
% F_max = 15 N is ILLUSTRATIVE: set it from your real flap and servo design.
%
% Needs in the same folder: AeroTech_H128W.eng, or_sim2.csv

clear; clc; close all;

target = 750;          % m
nMC    = 200;          % Monte Carlo flights
Fmax   = 15;           % N, maximum allowed total flap load

%% ---- Constants and tables (same as Phase 3) ----
[C.mt, C.mT, C.mProp] = readEng('AeroTech_H128W.eng');
C.A       = pi*(0.054/2)^2;
C.mDryNom = 0.345;

OR = readOR('or_sim2.csv');
[~, iA] = max(OR.h);
asc  = (1:numel(OR.t))' <= iA & OR.M > 0.05 & ~isnan(OR.Cd);
tabB = makeTable(OR.M(asc & OR.t <= C.mt(end)), OR.Cd(asc & OR.t <= C.mt(end)));
tabC = makeTable(OR.M(asc & OR.t >  C.mt(end)), OR.Cd(asc & OR.t >  C.mt(end)));

C.dM = 0.001; Mg = (0:C.dM:1.5)';
C.CdBurn  = interp1(tabB.M, tabB.Cd, min(max(Mg, tabB.M(1)), tabB.M(end)));
C.CdCoast = interp1(tabC.M, tabC.Cd, min(max(Mg, tabC.M(1)), tabC.M(end)));
C.CdPred  = interp1(tabC.M, tabC.Cd, min(max(0.3, tabC.M(1)), tabC.M(end)));

C.dtS = 0.002; C.nSub = 5; C.nS = round(20 / C.dtS);
C.accSigma = 0.5; C.baroSigma = 1.5;
C.glAmp = 40; C.glM0 = 0.85; C.glW = 0.1;
C.CdA_ab = 0.0015; C.rate = 5; C.Kp = 1/20;

%% ---- Nominal flight, three ways ----
p0 = struct('seed', 1, 'm_dry', 0.345, 'CdScale', 1, 'thrustScale', 1, 'accBias', 0.3, 'accBiasEst', 0.29);
exN = flyOnce(p0, C, false, target, inf);
exU = flyOnce(p0, C, true,  target, inf);
exL = flyOnce(p0, C, true,  target, Fmax);

fprintf('Nominal flight (target %d m):\n', target);
fprintf('  No airbrakes:        apogee %.1f m\n', exN.apogee);
fprintf('  Airbrakes, no limit: apogee %.1f m, peak flap load %.0f N\n', exU.apogee, exU.maxLoad);
fprintf('  Airbrakes, limited:  apogee %.1f m, peak flap load %.1f N (limit %d N)\n\n', exL.apogee, exL.maxLoad, Fmax);

%% ---- Monte Carlo (same random flights as Phase 3) ----
rng(0);
p = repmat(p0, nMC, 1);
for r = 1:nMC
    p(r).seed        = r;
    p(r).m_dry       = 0.345 * (1 + 0.03*randn);
    p(r).CdScale     = 1 + 0.05*randn;
    p(r).thrustScale = 1 + 0.03*randn;
    p(r).accBias     = 0.3*randn;
    p(r).accBiasEst  = p(r).accBias + 0.03*randn;
end

apo  = zeros(nMC, 3);   % columns: none, unlimited, limited
load = zeros(nMC, 2);   % peak flap load: unlimited, limited
fprintf('Running %d Monte Carlo flights (x3)...\n', nMC);
for r = 1:nMC
    o1 = flyOnce(p(r), C, false, target, inf);
    o2 = flyOnce(p(r), C, true,  target, inf);
    o3 = flyOnce(p(r), C, true,  target, Fmax);
    apo(r,:)  = [o1.apogee o2.apogee o3.apogee];
    load(r,:) = [o2.maxLoad o3.maxLoad];
    if mod(r, 50) == 0, fprintf('  %d / %d\n', r, nMC); end
end

e = apo - target;
fprintf('\n%-26s %14s %14s %14s\n', '', 'No airbrakes', 'No limit', 'Load-limited');
fprintf('%-26s %12.1f m %12.1f m %12.1f m\n', 'Mean apogee',           mean(apo));
fprintf('%-26s %12.1f m %12.1f m %12.1f m\n', 'Spread (1 std)',        std(apo));
fprintf('%-26s %12.1f m %12.1f m %12.1f m\n', 'Mean error vs target',  mean(e));
fprintf('%-26s %13.0f%% %13.0f%% %13.0f%%\n', 'Within ±10 m of target', 100*mean(abs(e) <= 10));
fprintf('%-26s %14s %12.0f N %12.1f N\n',     'Worst peak flap load', '—', max(load(:,1)), max(load(:,2)));
fprintf('%-26s %14s %12.0f N %12.1f N\n',     'Typical peak flap load', '—', median(load(:,1)), median(load(:,2)));

%% ---- Plots ----
figure('Name','Phase 3b — load-limited airbrakes','Color','w');

subplot(2,2,1);
plot(exU.hist(:,1), exU.hist(:,6), 'LineWidth', 1.5); hold on;
plot(exL.hist(:,1), exL.hist(:,6), 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Airbrake opening (0–1)'); ylim([0 1.05]);
title('Nominal flight: brake opening'); legend('No limit', 'Load-limited');

subplot(2,2,2);
semilogy(exU.hist(:,1), max(exU.hist(:,9), 0.1), 'LineWidth', 1.5); hold on;
semilogy(exL.hist(:,1), max(exL.hist(:,9), 0.1), 'LineWidth', 1.5);
yline(Fmax, 'k--', sprintf('Limit %d N', Fmax));
grid on; xlabel('Time (s)'); ylabel('Flap load (N, log scale)');
title('Nominal flight: load on the flaps'); legend('No limit', 'Load-limited', 'Location', 'northeast');

subplot(2,2,3);
histogram(apo(:,1), 20); hold on; histogram(apo(:,2), 20); histogram(apo(:,3), 20);
xline(target, 'k--', 'Target', 'LineWidth', 1.5);
grid on; xlabel('Apogee (m)'); ylabel('Flights');
title(sprintf('Monte Carlo, %d flights', nMC)); legend('No airbrakes', 'No limit', 'Load-limited');

subplot(2,2,4);
scatter([p.thrustScale], e(:,2), 12, 'filled'); hold on;
scatter([p.thrustScale], e(:,3), 12, 'filled'); yline(0, 'k--');
grid on; xlabel('Motor impulse (1 = nominal)'); ylabel('Apogee − target (m)');
title('Apogee error vs motor strength'); legend('No limit', 'Load-limited', 'Location', 'northwest');

sgtitle(sprintf('Phase 3b: peak flap load %.0f N → %.0f N, spread %.1f m → %.1f m', ...
    median(load(:,1)), median(load(:,2)), std(apo(:,2)), std(apo(:,3))));

%% ======================= LOCAL FUNCTIONS =======================

function out = flyOnce(p, C, useAB, target, Fmax)
    % One flight. Fmax = inf means no load limit.
    g = 9.80665;
    rng(p.seed);
    dtS = C.dtS; nSub = C.nSub; dtK = dtS*nSub;
    ts = (0:C.nS)' * dtS;
    T  = p.thrustScale * interp1(C.mt, C.mT, ts, 'linear', 0);
    I  = cumtrapz(ts, T);
    m  = p.m_dry + C.mProp * (1 - I/I(end));
    tBurn = C.mt(end);

    F = [1 dtK; 0 1]; B = [dtK^2/2; dtK]; Q = B*B' * 1.0^2; R = C.baroSigma^2;
    xk = [0; 0]; P = diag([1 0.1]);

    h = 0; v = 0; u = 0; uCmd = 0; hPred = NaN; kf = 0; maxLoad = 0;
    Hs = nan(floor(C.nS/nSub), 9);       % t, h, v, hEst, vEst, brake, hPred, baroUsed, flapLoad

    for i = 1:C.nS
        t = ts(i);

        % --- true physics ---
        [rho, aS] = atmosS(h);
        M   = abs(v) / aS;
        idx = min(round(M/C.dM) + 1, numel(C.CdBurn));
        if t <= tBurn, Cd = C.CdBurn(idx); else, Cd = C.CdCoast(idx); end
        q    = 0.5 * rho * v^2;                                   % true dynamic pressure
        Fab  = useAB * q * u * C.CdA_ab;                          % true load on the flaps
        maxLoad = max(maxLoad, Fab);
        D    = q * (p.CdScale*Cd*C.A) + Fab;
        a    = (T(i) - sign(v)*D) / m(i) - g;
        if h <= 0 && v <= 0 && a < 0, a = 0; end

        % --- flight computer (100 Hz) ---
        if mod(i, nSub) == 0
            kf = kf + 1;
            accR = a + g + p.accBias + C.accSigma*randn;
            xk = F*xk + B*(accR - p.accBiasEst - g);
            P  = F*P*F' + Q;
            used = false;
            if mod(kf, 2) == 0
                s  = exp(-((M - C.glM0)/C.glW)^2);
                hb = h + C.glAmp*s + 10*s*randn + C.baroSigma*randn;
                [~, aSe] = atmosS(xk(1));
                y = hb - xk(1); S = P(1,1) + R;
                if abs(xk(2))/aSe < 0.5 && y^2/S < 16
                    K  = P(:,1) / S;
                    xk = xk + K*y;
                    P  = P - K*P(1,:);
                    used = true;
                end
            end
            if useAB && t > tBurn + 0.2 && xk(2) > 0
                hPred = predictApogee(xk(1), xk(2), C);
                uWant = min(max(C.Kp * (hPred - target), 0), 1);
                rhoE  = atmosS(xk(1));
                qEst  = 0.5 * rhoE * xk(2)^2;                     % flight computer's estimate of q
                uMax  = min(1, Fmax / (qEst * C.CdA_ab));          % load limit (1 if Fmax = inf)
                uCmd  = min(uWant, uMax);
            else
                uCmd = 0;
            end
            Hs(kf,:) = [t h v xk(1) xk(2) u hPred used Fab];
        end

        u = u + max(min(uCmd - u, C.rate*dtS), -C.rate*dtS);
        v = v + a*dtS;
        h = h + v*dtS;
        if t > tBurn && v < 0, break; end
    end
    out.apogee  = h;
    out.maxLoad = maxLoad;
    out.hist    = Hs(1:kf,:);
end

function hp = predictApogee(h, v, C)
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
