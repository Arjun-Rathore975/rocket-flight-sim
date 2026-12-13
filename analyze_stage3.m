%% STAGE 3 — CHECK THE KALMAN FILTER RUNNING ON THE ESP32
% The ESP32 logs, every 10 ms: its raw inputs (Z accelerometer, barometer altitude)
% and its own Kalman filter outputs. This script feeds the SAME raw inputs through
% the same filter written in MATLAB (double precision) and compares.
%   * If the two agree to ~millimetres, the C++ port is correct.
%   * It also checks the real-time loop: does it hit 100 Hz, and how much of the
%     10 ms budget does each tick use?
%
% Recording: Stage 3 firmware, board flat and still for ~20 s, then lift it about
% 1 m (floor -> table, or up and down a few times), then still again for ~10 s.
% Rename the newest log in the project's logs folder to stage3_kf.log and upload it.

clear; clc; close all;
logFile = 'stage3_kf.log';
g = 9.80665;

%% ---- Read the log ----
L = strtrim(readlines(logFile));
hdr = L(startsWith(L, "# accBias="));
assert(~isempty(hdr), 'No "# accBias=" line: is this a Stage 3 log?');
p = sscanf(hdr(end), '# accBias=%f Q_ACC=%f Q_BIAS=%f R_BARO=%f DT=%f');
assert(numel(p) == 5, 'Old log format: re-record with the 3-state firmware.');
accBias = p(1); qAcc = p(2); qBias = p(3); Rb = p(4); dt = p(5);

L = L(L ~= "" & ~startsWith(L, "#") & ~startsWith(L, "t_us") & count(L, ",") == 7);
D = str2double(split(L, ","));            % "nan" -> NaN, which is what we want
D = D(~isnan(D(:,1)), :);

tus  = D(:,1);  accZ = D(:,2);  zB = D(:,3);
hE   = D(:,4);  vE   = D(:,5);  bE = D(:,6);  sE = D(:,7);  loopUs = D(:,8);
t    = (tus - tus(1)) / 1e6;              % s
N    = numel(t);

%% ---- Timing ----
per = diff(tus);                           % us between ticks
fprintf('Recording: %.1f s, %d ticks\n', t(end), N);
fprintf('Tick period: median %.0f us, worst %.0f us (target 10000)\n', median(per), max(per));
fprintf('Work per tick: median %.0f us, worst %.0f us -> %.0f%% of the budget used at worst\n', ...
        median(loopUs), max(loopUs), 100*max(loopUs)/10000);
fprintf('Barometer samples: %d (%.1f Hz)\n\n', nnz(~isnan(zB)), nnz(~isnan(zB))/t(end));

%% ---- Replay the same inputs through the MATLAB filter ----
% 3 states: altitude, velocity, accelerometer bias (same as the ESP32)
F = [1 dt -dt^2/2; 0 1 -dt; 0 0 1];  B = [dt^2/2; dt; 0];
Q = B*B'*qAcc^2 + diag([0 0 qBias^2*dt]);
x = [0; 0; 0];  P = diag([1 0.1 0.25]);
X = zeros(N,3);
for k = 1:N
    u = accZ(k) - accBias - g;
    if isnan(u), u = 0; end                 % accel dropout: coast, like the ESP32
    x = F*x + B*u;                          % predict (every tick, like the ESP32)
    P = F*P*F' + Q;
    if ~isnan(zB(k))                        % update when a baro sample arrived
        S = P(1,1) + Rb;  K = P(:,1)/S;
        x = x + K*(zB(k) - x(1));
        P = (eye(3) - K*[1 0 0])*P;
    end
    X(k,:) = x';
end
dh = hE - X(:,1);  dv = vE - X(:,2);  db = bE - X(:,3);
fprintf('ESP32 (float) vs MATLAB (double), same inputs:\n');
fprintf('  altitude: max difference %.2e m\n', max(abs(dh)));
fprintf('  velocity: max difference %.2e m/s\n', max(abs(dv)));
fprintf('  accel bias: max difference %.2e m/s^2\n', max(abs(db)));
fprintf('  (the log prints 4-5 decimals, so ~1e-4 is the floor)\n\n');

%% ---- How much smoother than the raw barometer? (still part at the start) ----
still = t > 3 & t < 15;            % first part of the recording, board still
okB = still & ~isnan(zB);
fprintf('Still on the table (3-15 s):\n');
fprintf('  barometer altitude noise: %.3f m (1 std)\n', std(zB(okB)));
fprintf('  Kalman altitude noise:    %.3f m (1 std)\n', std(hE(still)));

endW = t > t(end) - 5;                    % last 5 s (board resting after the lift)
fprintf('\nLast 5 s (board resting at its new height):\n');
fprintf('  barometer altitude: %.2f m (average)\n', mean(zB(endW & ~isnan(zB))));
fprintf('  Kalman altitude:    %.2f m\n', mean(hE(endW)));
fprintf('  Kalman velocity:    %.2f m/s (should be ~0)\n', mean(vE(endW)));
fprintf('  learned accel offset: %.2f m/s^2 (tilt / bias the filter found)\n', bE(end));

%% ---- Plots ----
f = figure('Visible','off', 'Color','w', 'Position',[100 100 1200 750]);

subplot(2,2,1);
plot(t, zB, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 4); hold on;
plot(t, hE, 'LineWidth', 1.5);
plot(t, hE + 2*sE, 'r:', t, hE - 2*sE, 'r:');
grid on; xlabel('Time (s)'); ylabel('Altitude (m)');
title('On-board Kalman filter vs raw barometer');
legend('Barometer', 'Kalman (ESP32)', '\pm2\sigma', 'Location', 'best');

subplot(2,2,2);
yyaxis left;  plot(t, vE, 'LineWidth', 1.5); ylabel('Velocity (m/s)');
yyaxis right; plot(t, bE, 'LineWidth', 1.2); ylabel('Learned accel offset (m/s^2)');
grid on; xlabel('Time (s)'); title('Velocity and learned accelerometer offset (ESP32)');

subplot(2,2,3);
plot(t, dh*1000, 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('ESP32 - MATLAB (mm)');
title(sprintf('Port check: max %.2f mm difference', 1000*max(abs(dh))));

subplot(2,2,4);
histogram(loopUs, 40); grid on; xline(10000, 'r--', '10 ms budget');
xlabel('Work per tick (\mus)'); ylabel('Ticks');
title(sprintf('Real-time: worst %.0f \\mus of 10000 \\mus', max(loopUs)));
set(gca, 'XScale', 'log');

sgtitle('Stage 3: Kalman filter running on the ESP32 at 100 Hz');
exportgraphics(f, 'stage3_kf.png', 'Resolution', 200);
fprintf('\nSaved stage3_kf.png\n');
