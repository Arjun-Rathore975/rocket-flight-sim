%% ROCKET FLIGHT SIM — PHASE 2d: tilt-proof altitude with a gyro attitude estimate
% Hardware stage 3 found the weak spot: the flight computer treats the
% accelerometer's Z axis as "straight up". Real rockets don't fly straight up:
% they leave a tilted rail, wobble, spin, and arc over towards apogee
% (a "gravity turn"). When the rocket is tilted, part of the motor's push is
% sideways, but the filter counts all of it as vertical.
%
% This script flies the rocket in 3D and compares two flight computers:
%   A) "Stage 3 filter": today's firmware. Z accel minus g = vertical accel.
%   B) "Tilt-compensated": on the pad, the accelerometer measures gravity, which
%      tells us which way is down. In flight that trick stops working (in free
%      flight the accelerometer can't feel gravity), so from launch on the gyro
%      tracks how the rocket rotates (a quaternion). The accelerometer reading
%      is rotated into the world frame, and only its vertical part goes into
%      the same 3-state Kalman filter.
%
% Sensors use the noise measured on the real hardware (stage 2/3) and the
% BMI088 settings now in the firmware (+-24 g accel, 47 Hz gyro filter).
%
% Needs in the same folder: rocket_sim_phase1c.m, AeroTech_H128W.eng, or_sim2.csv

run('rocket_sim_phase1c');        % rocket, motor and Cd tables (Phase 1c)
close all; clc;

g     = 9.80665;
dt    = 0.01;                      % 100 Hz flight computer
tPad  = 3;                         % s on the pad before ignition
nMC   = 40;                        % noise seeds per launch angle
angles = [0 5 10 15];              % launch rail tilt from vertical (deg)

% Sensors (measured where possible)
sens.accSig    = 0.012;            % m/s^2, BMI088 (stage 2 bench)
sens.accBias   = 0.03;             % m/s^2, per-axis turn-on bias (random +-)
sens.accRange  = 23.5*g;           % BMI088 clips here (+-24 g setting)
sens.hiSig     = 0.5;              % m/s^2, ADXL375 above that (still a guess)
sens.gyroSig   = deg2rad(0.1);     % rad/s, BMI088 at 47 Hz bandwidth (datasheet)
sens.gyroBias  = deg2rad(0.5);     % rad/s, turn-on bias (random +-), removed on the pad
sens.gyroScale = 0.003;            % 0.3% scale error (random +-)
sens.baroSig   = 0.18;             % m, BMP390 (stage 3)

% Filter tuning (same as the firmware)
kf.qAcc  = 0.10;  kf.qBias = 0.05;  kf.R = 0.17^2;

%% ---- One example flight, 10 deg rail ----
truth = flyTruth(10, rocket, motor, CdTab, g, dt, tPad);
rng(1);
meas  = makeSensors(truth, sens, g, dt);
exA   = runFilter('stage3', meas, truth, kf, g, dt, tPad, motor);
exB   = runFilter('tilt',   meas, truth, kf, g, dt, tPad, motor);

%% ---- Monte Carlo over launch angles ----
res = zeros(numel(angles), 2, 4, nMC);    % angle x filter x metric x seed
for a = 1:numel(angles)
    tr = flyTruth(angles(a), rocket, motor, CdTab, g, dt, tPad);
    for s = 1:nMC
        rng(100*a + s);
        m  = makeSensors(tr, sens, g, dt);
        rA = runFilter('stage3', m, tr, kf, g, dt, tPad, motor);
        rB = runFilter('tilt',   m, tr, kf, g, dt, tPad, motor);
        res(a,1,:,s) = [rA.rmsVcoast rA.maxH rA.delay rA.maxTiltErr];
        res(a,2,:,s) = [rB.rmsVcoast rB.maxH rB.delay rB.maxTiltErr];
    end
    apo(a) = max(tr.pos(:,3)); %#ok<SAGROW>
    tiltApo(a) = rad2deg(tr.tilt(tr.iApo)); %#ok<SAGROW>
end

%% ---- Results ----
fprintf('PHASE 2d: tilt-compensated altitude (%d seeds per launch angle)\n\n', nMC);
fprintf('%-8s %-9s %-11s | %-40s | %-40s\n', 'Rail', 'Apogee', 'Tilt at', ...
        'A) Stage 3 filter (Z = up)', 'B) Gyro tilt-compensated');
fprintf('%-8s %-9s %-11s | %-15s %-13s %-10s | %-15s %-13s %-10s\n', 'tilt', '', 'apogee', ...
        'Coast vel', 'Worst alt', 'Apogee', 'Coast vel', 'Worst alt', 'Apogee');
fprintf('%-8s %-9s %-11s | %-15s %-13s %-10s | %-15s %-13s %-10s\n', '', '', '', ...
        'RMS error', 'error', 'detected', 'RMS error', 'error', 'detected');
for a = 1:numel(angles)
    q = @(f,j) squeeze(res(a,f,j,:));
    fprintf('%-8s %-9s %-11s | %-15s %-13s %-10s | %-15s %-13s %-10s\n', ...
        sprintf('%d deg', angles(a)), sprintf('%.0f m', apo(a)), sprintf('%.0f deg', tiltApo(a)), ...
        pm(q(1,1),'m/s'), pm(q(1,2),'m'), dl(q(1,3)), ...
        pm(q(2,1),'m/s'), pm(q(2,2),'m'), dl(q(2,3)));
end
fprintf('\nCoast vel RMS error: burnout -> apogee, the speed the airbrake controller predicts apogee from.\n');
fprintf('Worst alt error: largest altitude error from ignition to apogee.\n');
fprintf('Apogee detected: seconds after the true apogee (median); "early" = before it.\n');
fprintf('Worst tilt-estimate error (filter B), all runs: %.2f deg\n', max(res(:,2,4,:), [], 'all'));

%% ---- Plots ----
f = figure('Visible','off', 'Color','w', 'Position',[100 100 1300 750]);
tk = truth.t;  fl = tk >= tPad & tk <= tk(truth.iApo) + 1;
cA = [0.85 0.33 0.10];  cB = [0 0.45 0.74];

subplot(2,2,1);
plot(tk(fl), rad2deg(truth.tilt(fl)), 'k', 'LineWidth', 2); hold on;
plot(tk(fl), rad2deg(exB.tiltEst(fl)), '--', 'Color', cB, 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Tilt from vertical (deg)');
title('Rocket tilt (10° rail): truth vs gyro estimate');
legend('Truth', 'Estimate (filter B)', 'Location', 'northwest');

subplot(2,2,2);
plot(tk(fl), exA.eH(fl), 'Color', cA, 'LineWidth', 1.5); hold on;
plot(tk(fl), exB.eH(fl), 'Color', cB, 'LineWidth', 1.5);
xline(tk(truth.iApo), 'k:', 'apogee');
grid on; xlabel('Time (s)'); ylabel('Altitude error (m)');
title('Altitude error, one 10° flight');
legend('A) Stage 3 filter', 'B) Tilt-compensated', 'Location', 'northwest');

subplot(2,2,3);
plot(tk(fl), exA.eV(fl), 'Color', cA, 'LineWidth', 1.5); hold on;
plot(tk(fl), exB.eV(fl), 'Color', cB, 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Vertical velocity error (m/s)');
title('Velocity error, one 10° flight');
legend('A) Stage 3 filter', 'B) Tilt-compensated', 'Location', 'northwest');

subplot(2,2,4);
mA = squeeze(mean(res(:,1,1,:), 4));
mB = squeeze(mean(res(:,2,1,:), 4));
hb = bar(angles, [mA(:) mB(:)]); grid on;
hb(1).FaceColor = cA;  hb(2).FaceColor = cB;   % same colours as the line plots
xlabel('Launch rail tilt (deg)'); ylabel('Coast velocity RMS error (m/s)');
title(sprintf('Velocity error the airbrakes would see (%d seeds each)', nMC));
legend('A) Stage 3 filter', 'B) Tilt-compensated', 'Location', 'northwest');

sgtitle('Phase 2d: gyro attitude estimate makes the altitude filter tilt-proof');
exportgraphics(f, 'phase2d.png', 'Resolution', 200);
fprintf('\nSaved phase2d.png\n');

%% ======================= LOCAL FUNCTIONS =======================

function tr = flyTruth(railDeg, rocket, motor, CdTab, g, dt, tPad)
% 3D flight. The rocket leaves a rail tilted railDeg towards +x. After the
% rail its nose follows the airflow (a stable rocket points into the wind it
% makes), so it gradually arcs over: a gravity turn. On top of that: a small
% pitch wobble right after the rail, and a slow roll from fin misalignment.
    h  = 0.001;                                   % 1 kHz truth integration
    railLen = 1.0;                                % m
    th0 = deg2rad(railDeg);
    T_end = tPad + 40;
    n = round(T_end/h) + 1;
    p = zeros(3,1); v = zeros(3,1);
    P = zeros(n,3); V = zeros(n,3); A = zeros(n,3); TH = zeros(n,1); PHI = zeros(n,1);
    phi = 0; launched = false; tRail = NaN; iApo = NaN; thBase = th0;
    for i = 1:n
        t = (i-1)*h;  tf = t - tPad;              % time since ignition
        % thrust, mass (same model as Phase 1c)
        if tf >= 0 && tf <= motor.t_burn
            T = interp1(motor.t, motor.T, tf);  I = interp1(motor.tg, motor.Ig, tf);
        elseif tf > motor.t_burn
            T = 0; I = motor.I_total;
        else
            T = 0; I = 0;
        end
        m = rocket.m_dry + motor.m_prop*(1 - I/motor.I_total);
        % nose direction: rail angle until the rail is cleared, then the airflow
        sp = norm(v);
        if ~launched || norm(p) < railLen
            th = th0;
        else
            if isnan(tRail), tRail = t; end
            % weathercocking: the nose swings towards the airflow, but a real
            % rocket can only turn so fast (first-order lag + rate limit)
            if sp > 3
                thVel = atan2(v(1), v(3));
                dth = (thVel - thBase)/0.15;
                thBase = thBase + max(min(dth, deg2rad(90)), -deg2rad(90))*h;
            end
            tw = t - tRail;
            th = thBase + deg2rad(2)*exp(-tw/0.4)*sin(2*pi*4*tw);   % rail-exit wobble
        end
        u = [sin(th); 0; cos(th)];                % nose direction (world)
        % drag along -velocity (Phase 1c Cd tables)
        [rho, a_snd] = atmosR(p(3));
        M = sp/a_snd;
        if tf <= motor.t_burn, tab = CdTab.burn; else, tab = CdTab.coast; end
        Cd = interp1(tab.M, tab.Cd, min(max(M, tab.M(1)), tab.M(end)));
        D = 0.5*rho*sp^2*Cd*rocket.A;
        if sp > 0, Dv = -D*v/sp; else, Dv = [0;0;0]; end
        acc = (T*u + Dv)/m + [0;0;-g];
        if ~launched                               % sitting on the rail
            if T/m > g*cos(th0) + 0.1, launched = true; else, acc = [0;0;0]; end
        end
        if launched && norm(p) < railLen          % rail: motion only along the rail
            acc = dot(acc, u)*u;
        end
        % roll: fins spin it up to ~1 rev/s by the end of the boost
        phiDot = 2*pi*min(max(tf,0)/motor.t_burn, 1);
        P(i,:) = p'; V(i,:) = v'; A(i,:) = acc'; TH(i) = th; PHI(i) = phi;
        if launched && isnan(iApo) && norm(p) > railLen && v(3) < 0, iApo = i; end
        v = v + acc*h;  p = p + v*h;  phi = phi + phiDot*h;
        if ~isnan(iApo) && t > (iApo-1)*h + 3, n = i; break; end
    end
    P = P(1:n,:); V = V(1:n,:); A = A(1:n,:); TH = TH(1:n); PHI = PHI(1:n);
    % sample at the flight-computer rate
    step = round(dt/h);  idx = (1:step:n)';
    tr.t = (idx-1)*h;
    tr.pos = P(idx,:); tr.vel = V(idx,:); tr.acc = A(idx,:);
    tr.th = TH(idx);  tr.phi = PHI(idx);  tr.tilt = abs(tr.th);
    [~, tr.iApo] = max(tr.pos(:,3));
    % body angular rate: R = Ry(th) * Rz(phi)  ->  w_body = thDot*Rz(phi)'*ey + phiDot*ez
    thD = gradient(TH, h);  phD = gradient(PHI, h);
    W = zeros(n,3);
    for i = 1:n
        c = cos(PHI(i)); s = sin(PHI(i));
        W(i,:) = [thD(i)*s, thD(i)*c, phD(i)];
    end
    tr.wBody = W(idx,:);
    % what a perfect accelerometer feels: specific force in the body frame
    tr.fBody = zeros(numel(idx),3);
    for k = 1:numel(idx)
        R = rotY(tr.th(k)) * rotZ(tr.phi(k));
        tr.fBody(k,:) = (R' * (tr.acc(k,:)' - [0;0;-g]))';
    end
end

function m = makeSensors(tr, s, g, dt)
    N = numel(tr.t);
    bA = s.accBias * (2*rand(1,3) - 1);
    acc = tr.fBody + bA + s.accSig*randn(N,3);
    hi = abs(tr.fBody) > s.accRange;               % BMI088 clipped: ADXL375 takes over
    acc(hi) = tr.fBody(hi) + s.hiSig*randn(nnz(hi),1);
    bG = s.gyroBias * (2*rand(1,3) - 1);
    sc = 1 + s.gyroScale * (2*rand(1,3) - 1);
    m.gyro = tr.wBody .* sc + bG + s.gyroSig*randn(N,3);
    m.acc  = acc;
    m.hasBaro = mod((0:N-1)', 2) == 0;             % 50 Hz
    m.baro = nan(N,1);
    m.baro(m.hasBaro) = tr.pos(m.hasBaro,3) + s.baroSig*randn(nnz(m.hasBaro),1);
end

function r = runFilter(kind, m, tr, kf, g, dt, tPad, motor)
    N = numel(tr.t);
    pad = tr.t < tPad - 0.3;                       % still on the rail
    baro0 = mean(m.baro(pad & m.hasBaro), 'omitnan');
    if strcmp(kind, 'stage3')
        % today's firmware: Z axis = up, its bias measured on the pad
        uz = m.acc(:,3);
        accBias = mean(uz(pad)) - g;
        aVert = uz - accBias - g;
        tiltEst = zeros(N,1);
    else
        % pad: gravity tells us which way is down, the gyro tells us its own bias
        f0 = mean(m.acc(pad,:))';
        gB = mean(m.gyro(pad,:))';
        q = quatFromDown(f0);                      % body -> world
        aVert = zeros(N,1); tiltEst = zeros(N,1);
        for k = 1:N
            if k > 1 && ~pad(k)                    % from launch on, follow the gyro
                q = quatMul(q, quatFromRotVec((m.gyro(k,:)' - gB)*dt));
                q = q/norm(q);
            end
            fW = quatRot(q, m.acc(k,:)');          % accelerometer reading in the world frame
            aVert(k) = fW(3) - g;
            zW = quatRot(q, [0;0;1]);              % where the nose points
            tiltEst(k) = acos(min(max(zW(3), -1), 1));
        end
        aVert(pad) = aVert(pad) - mean(aVert(pad));   % same pad zeroing as Stage 3
    end
    % the same 3-state Kalman filter as the ESP32: [alt; vel; accel offset]
    F = [1 dt -dt^2/2; 0 1 -dt; 0 0 1];  B = [dt^2/2; dt; 0];
    Q = B*B'*kf.qAcc^2 + diag([0 0 kf.qBias^2*dt]);
    x = [0;0;0]; P = diag([1 0.1 0.25]); X = zeros(N,3);
    for k = 1:N
        x = F*x + B*aVert(k);  P = F*P*F' + Q;
        if m.hasBaro(k)
            S = P(1,1) + kf.R;  K = P(:,1)/S;
            x = x + K*(m.baro(k) - baro0 - x(1));
            P = (eye(3) - K*[1 0 0])*P;
        end
        X(k,:) = x';
    end
    hT = tr.pos(:,3);  vT = tr.vel(:,3);
    r.eH = X(:,1) - hT;  r.eV = X(:,2) - vT;  r.tiltEst = tiltEst;
    fl = tr.t >= tPad & (1:N)' <= tr.iApo;
    r.maxH = max(abs(r.eH(fl)));
    coast = tr.t > tPad + motor.t_burn & (1:N)' <= tr.iApo;
    r.rmsVcoast = sqrt(mean(r.eV(coast).^2));
    % apogee: vertical speed negative for 5 samples, armed 0.5 s after burnout
    armed = tr.t > tPad + motor.t_burn + 0.5;
    iA = firstRunR(armed & X(:,2) < 0, 5);
    if isnan(iA), r.delay = NaN; r.apoErrH = NaN;
    else, r.delay = tr.t(iA) - tr.t(tr.iApo); r.apoErrH = X(iA,1) - hT(tr.iApo); end
    if strcmp(kind, 'tilt'), r.maxTiltErr = rad2deg(max(abs(tiltEst(fl) - tr.tilt(fl))));
    else, r.maxTiltErr = NaN; end
end

% ---- quaternion helpers (q = [w x y z], body -> world) ----
function q = quatFromDown(f)
    % rotation that takes the measured "up" (body) onto world +z
    a = f/norm(f);  b = [0;0;1];
    c = cross(a,b);  d = dot(a,b);
    if norm(c) < 1e-9, q = [1;0;0;0]; return; end
    q = [1 + d; c];  q = q/norm(q);
end
function q = quatFromRotVec(r)
    ang = norm(r);
    if ang < 1e-12, q = [1; r/2]; else, q = [cos(ang/2); sin(ang/2)*r/ang]; end
end
function q = quatMul(a, b)
    q = [a(1)*b(1) - a(2:4)'*b(2:4);
         a(1)*b(2:4) + b(1)*a(2:4) + cross(a(2:4), b(2:4))];
end
function v = quatRot(q, u)
    w = q(1); r = q(2:4);
    v = u + 2*cross(r, cross(r, u) + w*u);
end

function R = rotY(a), R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)]; end
function R = rotZ(a), R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1]; end

function [rho, a_snd] = atmosR(h)
    T0 = 288.15; L = 0.0065; p0 = 101325; R = 287.05; g = 9.80665;
    h  = max(h, 0);  Tk = T0 - L*h;
    p  = p0 * (Tk/T0)^(g/(R*L));
    rho = p/(R*Tk);  a_snd = sqrt(1.4*R*Tk);
end

function idx = firstRunR(c, n)
    cnt = 0; idx = NaN;
    for i = 1:numel(c)
        if c(i), cnt = cnt + 1; else, cnt = 0; end
        if cnt >= n, idx = i; return; end
    end
end

function s = pm(x, u)
    s = sprintf('%.2f±%.2f %s', mean(x,'omitnan'), std(x,'omitnan'), u);
end
function s = dl(x)
    md = median(x, 'omitnan');
    if isnan(md), s = 'missed'; elseif md < 0, s = sprintf('%.2f s early', -md);
    else, s = sprintf('+%.2f s', md); end
end
