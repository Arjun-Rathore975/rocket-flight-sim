%% ROCKET FLIGHT SIM — PHASE 1: vertical flight to apogee
% Models thrust (from a thrust curve), gravity, drag and mass loss.
% State = [altitude h (m); velocity v (m/s)]. Integrated with ode45.
% Next steps: swap in a real motor (.eng file) and compare apogee vs OpenRocket.

clear; clc; close all;

%% ---- Rocket parameters (edit these to match your OpenRocket design) ----
rocket.m_dry  = 1.20;      % kg, rocket mass WITHOUT propellant (incl. empty motor casing)
rocket.d      = 0.054;     % m, body diameter (54 mm)
rocket.Cd     = 0.50;      % drag coefficient (OpenRocket will give you a better value)
rocket.A      = pi*(rocket.d/2)^2;   % m^2, reference area

%% ---- Motor ----
% PLACEHOLDER thrust curve (roughly H-class). Replace with a real motor:
%   download a .eng file from thrustcurve.org, upload it, and use:
%   [motor.t, motor.T, motor.m_prop] = readEng('YourMotor.eng');
motor.t      = [0   0.05 0.20 0.50 1.00 1.40 1.60];   % s
motor.T      = [0   180  160  150  140  60   0  ];    % N
motor.m_prop = 0.10;                                 % kg of propellant

% Precompute cumulative impulse so mass can drop in proportion to impulse burned
tg = linspace(0, motor.t(end), 500);
Tg = interp1(motor.t, motor.T, tg);
Ig = cumtrapz(tg, Tg);
motor.tg = tg; motor.Ig = Ig; motor.I_total = Ig(end); motor.t_burn = motor.t(end);

fprintf('Total impulse: %.1f N·s | Burn time: %.2f s | Avg thrust: %.1f N\n', ...
        motor.I_total, motor.t_burn, motor.I_total/motor.t_burn);

%% ---- Simulate ----
x0   = [0; 0];                       % start on the pad at rest
opts = odeset('Events', @(t,x) apogeeEvent(t,x,motor), 'RelTol',1e-8, 'AbsTol',1e-8, 'MaxStep',0.01);
[t, x] = ode45(@(t,x) dynamics(t,x,rocket,motor), [0 120], x0, opts);

h = x(:,1); v = x(:,2);

% Recompute forces/acceleration along the trajectory for plotting
a = zeros(size(t)); T = a; D = a; m = a;
for k = 1:numel(t)
    [dx, info] = dynamics(t(k), x(k,:)', rocket, motor);
    a(k) = dx(2); T(k) = info.T; D(k) = info.D; m(k) = info.m;
end

%% ---- Results ----
[h_max, i_ap] = max(h);
fprintf('\nApogee:          %.1f m  (%.0f ft)\n', h_max, h_max*3.28084);
fprintf('Time to apogee:  %.2f s\n', t(i_ap));
fprintf('Max velocity:    %.1f m/s  (Mach %.2f)\n', max(v), max(v)/343);
fprintf('Max acceleration: %.1f g\n', max(a)/9.81);

%% ---- Plots ----
figure('Name','Phase 1 — vertical flight','Color','w');
subplot(2,2,1); plot(t,h,'LineWidth',1.5); grid on; xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude')
hold on; plot(t(i_ap), h_max, 'ro'); text(t(i_ap), h_max, sprintf('  apogee %.0f m', h_max));
subplot(2,2,2); plot(t,v,'LineWidth',1.5); grid on; xlabel('Time (s)'); ylabel('Velocity (m/s)'); title('Velocity')
subplot(2,2,3); plot(t,a/9.81,'LineWidth',1.5); grid on; xlabel('Time (s)'); ylabel('Acceleration (g)'); title('Acceleration')
subplot(2,2,4); plot(t,T,t,D,'LineWidth',1.5); grid on; xlabel('Time (s)'); ylabel('Force (N)'); title('Thrust vs drag'); legend('Thrust','Drag')

%% ======================= LOCAL FUNCTIONS =======================

function [dx, info] = dynamics(t, x, rocket, motor)
    h = x(1); v = x(2);
    g = 9.80665;

    % Thrust and current mass
    if t <= motor.t_burn
        T = interp1(motor.t, motor.T, t);
        I = interp1(motor.tg, motor.Ig, t);
    else
        T = 0; I = motor.I_total;
    end
    m = rocket.m_dry + motor.m_prop * (1 - I/motor.I_total);

    % Drag (always opposes motion)
    rho = atmosDensity(h);
    D = 0.5 * rho * v^2 * rocket.Cd * rocket.A;

    acc = (T - sign(v)*D)/m - g;

    % Sitting on the pad: can't fall through the ground before thrust > weight
    if h <= 0 && v <= 0 && acc < 0
        acc = 0;
    end

    dx = [v; acc];
    info.T = T; info.D = D; info.m = m;
end

function rho = atmosDensity(h)
    % ISA troposphere model (valid to ~11 km)
    T0 = 288.15; L = 0.0065; p0 = 101325; R = 287.05; g = 9.80665;
    h = max(h, 0);
    Tk = T0 - L*h;
    p  = p0 * (Tk/T0)^(g/(R*L));
    rho = p / (R*Tk);
end

function [value, isterminal, direction] = apogeeEvent(t, x, motor)
    % Stop when velocity crosses zero going downward, after the motor has lit
    value      = x(2);
    isterminal = t > 0.5*motor.t_burn;
    direction  = -1;
end

function [t, T, m_prop] = readEng(filename)
    % Reads a RASP .eng thrust-curve file (thrustcurve.org format)
    lines = strtrim(readlines(filename));
    lines = lines(lines ~= "" & ~startsWith(lines, ";"));
    header = split(lines(1));
    m_prop = str2double(header(5));          % propellant mass (kg)
    data = str2double(split(lines(2:end)));
    data = data(all(~isnan(data),2), :);
    t = [0; data(:,1)]';  T = [0; data(:,2)]';
    [t, iu] = unique(t); T = T(iu);
end
