%% ROCKET FLIGHT SIM — PHASE 1c: Mach-dependent drag coefficient
% Same as Phase 1, but Cd now changes with Mach number instead of being fixed.
% Cd(Mach) lookup tables are built from OpenRocket's own simulation export,
% with separate tables for the burn phase and the coast phase
% (OpenRocket gives less base drag while the motor is firing).
%
% Needs in the same folder: AeroTech_H128W.eng, or_sim2.csv

clear; clc; close all;

%% ---- Rocket ----
rocket.m_dry = 0.345;                 % kg, 0.237 rocket + 0.108 empty H128W casing
rocket.d     = 0.054;                 % m
rocket.A     = pi*(rocket.d/2)^2;     % m^2

%% ---- Motor ----
[motor.t, motor.T, motor.m_prop] = readEng('AeroTech_H128W.eng');
tg = linspace(0, motor.t(end), 500);
Ig = cumtrapz(tg, interp1(motor.t, motor.T, tg));
motor.tg = tg; motor.Ig = Ig; motor.I_total = Ig(end); motor.t_burn = motor.t(end);

%% ---- Build Cd(Mach) tables from OpenRocket ----
OR = readOR('or_sim2.csv');
[~, iA] = max(OR.h);
ascent = (1:numel(OR.t))' <= iA & OR.M > 0.05 & ~isnan(OR.Cd);   % skip apogee spike (M ~ 0)
burn   = ascent & OR.t <= motor.t_burn;
coast  = ascent & OR.t >  motor.t_burn;

CdTab.burn  = makeTable(OR.M(burn),  OR.Cd(burn));
CdTab.coast = makeTable(OR.M(coast), OR.Cd(coast));

fprintf('Cd tables: burn %d points (M %.2f–%.2f), coast %d points (M %.2f–%.2f)\n', ...
    numel(CdTab.burn.M),  CdTab.burn.M(1),  CdTab.burn.M(end), ...
    numel(CdTab.coast.M), CdTab.coast.M(1), CdTab.coast.M(end));

%% ---- Simulate ----
opts = odeset('Events', @(t,x) apogeeEvent(t,x,motor), 'RelTol',1e-8, 'AbsTol',1e-8, 'MaxStep',0.01);
[t, x] = ode45(@(t,x) dynamics(t,x,rocket,motor,CdTab), [0 120], [0;0], opts);
h = x(:,1); v = x(:,2);

Cd = zeros(size(t)); M = Cd;
for k = 1:numel(t)
    [~, info] = dynamics(t(k), x(k,:)', rocket, motor, CdTab);
    Cd(k) = info.Cd; M(k) = info.M;
end

%% ---- Compare against OpenRocket and Phase 1 ----
[hMax, iMy] = max(h);
orT = OR.t(1:iA); orH = OR.h(1:iA); orV = OR.v(1:iA);
pct = @(a,b) 100*(a-b)/b;

fprintf('\n%-16s %13s %13s %12s\n', '', 'Phase 1c', 'OpenRocket', 'Diff');
fprintf('%-16s %11.1f m %11.1f m %+10.1f%%\n',   'Apogee',         hMax,   orH(end), pct(hMax, orH(end)));
fprintf('%-16s %9.1f m/s %9.1f m/s %+10.1f%%\n', 'Max velocity',   max(v), max(orV), pct(max(v), max(orV)));
fprintf('%-16s %11.2f s %11.2f s %+10.1f%%\n',   'Time to apogee', t(iMy), orT(end), pct(t(iMy), orT(end)));
fprintf('\n(Phase 1, fixed Cd = 0.68, gave +1.2%% apogee and +2.0%% max velocity)\n');

%% ---- Plots ----
figure('Name','Phase 1c — Mach-dependent Cd','Color','w');

subplot(2,2,1);
plot(t, h, 'LineWidth', 2); hold on; plot(orT, orH, '--', 'LineWidth', 2);
grid on; xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude');
legend(sprintf('Phase 1c (%.0f m)', hMax), sprintf('OpenRocket (%.0f m)', orH(end)), 'Location','southeast');

subplot(2,2,2);
plot(t, v, 'LineWidth', 2); hold on; plot(orT, orV, '--', 'LineWidth', 2);
grid on; xlabel('Time (s)'); ylabel('Velocity (m/s)'); title('Velocity');
legend('Phase 1c', 'OpenRocket');

subplot(2,2,3);
plot(CdTab.burn.M,  CdTab.burn.Cd,  'LineWidth', 2); hold on;
plot(CdTab.coast.M, CdTab.coast.Cd, 'LineWidth', 2);
yline(0.68, 'k--', 'Phase 1 fixed Cd');
grid on; xlabel('Mach number'); ylabel('Cd'); title('Cd lookup tables');
legend('Burn', 'Coast', 'Location', 'northwest');

subplot(2,2,4);
plot(t, Cd, 'LineWidth', 2); hold on;
plot(orT, OR.Cd(1:iA), '--', 'LineWidth', 2);
grid on; xlabel('Time (s)'); ylabel('Cd'); title('Cd during flight');
ylim([0.5 1]); legend('Phase 1c', 'OpenRocket');

sgtitle(sprintf('Phase 1c: Mach-dependent Cd — apogee difference %+.2f%%', pct(hMax, orH(end))));

%% ======================= LOCAL FUNCTIONS =======================

function [dx, info] = dynamics(t, x, rocket, motor, CdTab)
    h = x(1); v = x(2);
    g = 9.80665;

    if t <= motor.t_burn
        T = interp1(motor.t, motor.T, t);
        I = interp1(motor.tg, motor.Ig, t);
    else
        T = 0; I = motor.I_total;
    end
    m = rocket.m_dry + motor.m_prop * (1 - I/motor.I_total);

    [rho, a_snd] = atmos(h);
    M = abs(v) / a_snd;                          % Mach number
    if t <= motor.t_burn
        Cd = lookupCd(CdTab.burn, M);
    else
        Cd = lookupCd(CdTab.coast, M);
    end
    D = 0.5 * rho * v^2 * Cd * rocket.A;

    acc = (T - sign(v)*D)/m - g;
    if h <= 0 && v <= 0 && acc < 0
        acc = 0;                                 % sitting on the pad
    end

    dx = [v; acc];
    info.T = T; info.D = D; info.m = m; info.Cd = Cd; info.M = M;
end

function [rho, a_snd] = atmos(h)
    % ISA troposphere: density and speed of sound
    T0 = 288.15; L = 0.0065; p0 = 101325; R = 287.05; g = 9.80665;
    h  = max(h, 0);
    Tk = T0 - L*h;
    p  = p0 * (Tk/T0)^(g/(R*L));
    rho   = p / (R*Tk);
    a_snd = sqrt(1.4 * R * Tk);
end

function tab = makeTable(M, Cd)
    % Turn scattered (Mach, Cd) points into a clean lookup table:
    % sort by Mach and average any points with the same Mach
    [tab.M, ~, k] = unique(round(M, 3));
    tab.Cd = accumarray(k, Cd, [], @mean);
end

function c = lookupCd(tab, M)
    % Interpolate; hold the end values outside the table's Mach range
    M = min(max(M, tab.M(1)), tab.M(end));
    c = interp1(tab.M, tab.Cd, M);
end

function [value, isterminal, direction] = apogeeEvent(t, x, motor)
    value      = x(2);
    isterminal = t > 0.5*motor.t_burn;
    direction  = -1;
end

function OR = readOR(fname)
    % Reads an OpenRocket CSV export (needs "Include field descriptions" ticked)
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
    % Reads a RASP .eng thrust-curve file (thrustcurve.org format)
    lines = strtrim(readlines(filename));
    lines = lines(lines ~= "" & ~startsWith(lines, ";"));
    header = split(lines(1));
    m_prop = str2double(header(5));
    data = str2double(split(lines(2:end)));
    data = data(all(~isnan(data),2), :);
    t = [0; data(:,1)]';  T = [0; data(:,2)]';
    [t, iu] = unique(t); T = T(iu);
end
