%% Stage 3b: tilt-compensated Kalman filter on the ESP32 - check + comparison
% Reads stage3b.log (Serial Monitor log of the firmware with -D STAGE=3 -D TILT=1)
% and does three things:
%   1. Port check: replays the ESP32's attitude estimate + Kalman filter in
%      MATLAB (double precision) on the same logged inputs - they must agree.
%   2. Comparison: runs the OLD stage 3 filter (Z axis = up) on the same data,
%      so you can see what the tilt compensation fixes.
%   3. Real-time check: loop timing.
clear; clc; close all;
logFile = 'stage3b.log';
g = 9.80665;

%% Read the log
L = string(splitlines(fileread(logFile)));
h1 = L(startsWith(L, "# STAGE3B"));
h2 = L(startsWith(L, "# q0="));
assert(~isempty(h1) && ~isempty(h2), 'No stage 3b header found - is this a TILT=1 log?');
p = sscanf(h1(end), '# STAGE3B accBias=%f Q_ACC=%f Q_BIAS=%f R_BARO=%f DT=%f KP_ATT=%f QUIET=%f');
accBias = p(1); qAcc = p(2); qBias = p(3); Rb = p(4); dt = p(5); Kp = p(6); quietTol = p(7);
q2 = sscanf(h2(end), '# q0=%f,%f,%f,%f gyroBias=%f,%f,%f tilt0=%f');
q0 = q2(1:4); gb = q2(5:7);
data = L(~startsWith(L, "#") & count(L, ",") == 15 & ~startsWith(L, "t_us"));
D = str2double(split(data, ","));
D = D(all(~isnan(D(:, [1 9 12 13])), 2) | isnan(D(:,2)), :);     % keep dropout rows
t   = (D(:,1) - D(1,1)) / 1e6;
acc = D(:, 2:4);  gyr = D(:, 5:7);  zB = D(:, 8);
tiltE = D(:, 9);  avE = D(:, 10);  quietE = D(:, 11);
hE = D(:, 12);  vE = D(:, 13);  bE = D(:, 14);  loopUs = D(:, 16);
N = numel(t);
fprintf('Recording: %.1f s, %d ticks, %d baro samples\n', t(end), N, nnz(~isnan(zB)));

%% 1. Replay the ESP32 (attitude + 3-state KF) in double precision
q = q0;  X = zeros(N, 3);  tiltM = nan(N,1);  avM = nan(N,1);
F = [1 dt -dt^2/2; 0 1 -dt; 0 0 1];  B = [dt^2/2; dt; 0];
Q = B*B'*qAcc^2 + diag([0 0 qBias^2*dt]);
x = [0;0;0];  P = diag([1 0.1 0.25]);
for k = 1:N
    a = acc(k,:)';  w = gyr(k,:)';
    if any(isnan(a))
        u = 0;
    else
        w = w - gb;
        an = norm(a);
        if abs(an - g) < quietTol
            v = [2*(q(2)*q(4) - q(1)*q(3)); 2*(q(3)*q(4) + q(1)*q(2)); 1 - 2*(q(2)^2 + q(3)^2)];
            w = w + Kp * cross(a/an, v);
        end
        hlf = 0.5*dt*w;
        q = [q(1) - q(2)*hlf(1) - q(3)*hlf(2) - q(4)*hlf(3);
             q(2) + q(1)*hlf(1) + q(3)*hlf(3) - q(4)*hlf(2);
             q(3) + q(1)*hlf(2) + q(4)*hlf(1) - q(2)*hlf(3);
             q(4) + q(1)*hlf(3) + q(2)*hlf(2) - q(3)*hlf(1)];
        q = q / norm(q);
        R3 = [2*(q(2)*q(4) - q(1)*q(3)), 2*(q(3)*q(4) + q(1)*q(2)), 1 - 2*(q(2)^2 + q(3)^2)];
        u = R3*a - g - accBias;
        avM(k) = u;
    end
    tiltM(k) = acosd(min(1, max(-1, 1 - 2*(q(2)^2 + q(3)^2))));
    x = F*x + B*u;  P = F*P*F' + Q;
    if ~isnan(zB(k))
        S = P(1,1) + Rb;  K = P(:,1)/S;
        x = x + K*(zB(k) - x(1));  P = (eye(3) - K*[1 0 0])*P;
    end
    X(k,:) = x';
end
fprintf('\nPort check (ESP32 float vs MATLAB double, same inputs):\n');
fprintf('  tilt:      max difference %.2e deg\n', max(abs(tiltE - tiltM)));
fprintf('  altitude:  max difference %.2e m\n',   max(abs(hE - X(:,1))));
fprintf('  velocity:  max difference %.2e m/s\n', max(abs(vE - X(:,2))));
fprintf('  (the log prints 3-5 decimals, so ~1e-3 deg / ~1e-4 m is the floor)\n');

%% 2. The OLD stage 3 filter (Z axis = up) on the same data, for comparison
az = acc(:,3);
still = t < 1.5 & ~isnan(az);
accBiasZ = mean(az(still)) - g;              % its start-up calibration
x = [0;0;0];  P = diag([1 0.1 0.25]);  XA = zeros(N,3);
for k = 1:N
    u = az(k) - accBiasZ - g;  if isnan(u), u = 0; end
    x = F*x + B*u;  P = F*P*F' + Q;
    if ~isnan(zB(k))
        S = P(1,1) + Rb;  K = P(:,1)/S;
        x = x + K*(zB(k) - x(1));  P = (eye(3) - K*[1 0 0])*P;
    end
    XA(k,:) = x';
end
% Reference: smoothed barometer (the truth is slow here, so a 2 s average is fine)
zi = fillmissing(zB, 'linear');  ref = movmean(zi, round(2/dt));
fprintf('\nOld (Z = up) vs new (tilt-compensated), whole recording:\n');
fprintf('  max |altitude - smoothed baro|:  %.2f m  ->  %.2f m\n', max(abs(XA(:,1) - ref)), max(abs(hE - ref)));
fprintf('  RMS velocity (board mostly still): %.3f m/s  ->  %.3f m/s\n', rms(XA(:,2)), rms(vE));
fprintf('  max tilt during the test: %.0f deg\n', max(tiltE));
fprintf('  time the accel correction was active: %.0f%%\n', 100*mean(quietE == 1));

%% 3. Real time
dT = diff(D(:,1));
fprintf('\nTick period: median %.0f us, worst %.0f us\n', median(dT), max(dT));
fprintf('Work per tick: median %.0f us, worst %.0f us (budget 10000 us)\n', median(loopUs), max(loopUs));

%% Plots
f = figure('Color', 'w', 'Position', [100 100 1200 800]);
subplot(2,2,1);
plot(t, tiltE, 'LineWidth', 1.5); grid on;
xlabel('Time (s)'); ylabel('Tilt from vertical (deg)'); title('Board tilt (gyro + accel, on the ESP32)');
subplot(2,2,2);
plot(t, zB, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 3); hold on;
plot(t, XA(:,1), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5);
plot(t, hE, 'Color', [0 0.45 0.74], 'LineWidth', 1.5); grid on;
xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude');
legend('Barometer', 'Old: Z = up', 'New: tilt-compensated (ESP32)', 'Location', 'best');
subplot(2,2,3);
plot(t, XA(:,2), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2); hold on;
plot(t, vE, 'Color', [0 0.45 0.74], 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('Vertical velocity (m/s)'); title('Velocity (should be ~0 when still)');
legend('Old: Z = up', 'New: tilt-compensated', 'Location', 'best');
subplot(2,2,4);
plot(t, 1000*(hE - X(:,1)), 'LineWidth', 1); grid on;
xlabel('Time (s)'); ylabel('ESP32 - MATLAB (mm)');
title(sprintf('Port check: max %.2f mm altitude difference', 1000*max(abs(hE - X(:,1)))));
sgtitle('Stage 3b: tilt-compensated Kalman filter running on the ESP32');
exportgraphics(f, 'stage3b_tilt.png', 'Resolution', 150);
fprintf('\nSaved stage3b_tilt.png\n');
