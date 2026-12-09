%% STAGE 2 — SENSOR NOISE AND BIAS FROM A STILL RECORDING
% Reads a Stage 2 log (CSV printed by the ESP32 and saved by PlatformIO's Serial Monitor),
% and measures each sensor's noise (standard deviation) and bias (constant offset).
% The results replace the guessed values in the simulator (acc.sigma, acc.bias, baro.sigma).
%
% How to record the log:
%   1. Board flat on a table, Z axis pointing up (component side up), nothing touching it.
%   2. Build + upload with STAGE=2, open the Serial Monitor, leave it for 10+ minutes.
%   3. Close the monitor. The log is the newest "device-monitor-*.log" in the project's logs folder.
%   4. Rename it stage2_still.log, upload it to MATLAB Drive next to this script, run this script.
% Any sensor that wasn't connected shows up as NaN and is skipped.

clear; clc; close all;

logFile = 'stage2_still.log';   % <- your log file name
trimStart = 60;                 % s ignored at the start (you were still touching the table)
trimEnd   = 5;                  % s ignored at the end

g = 9.80665;

%% ---- Read the log: keep only complete data lines ----
L = strtrim(readlines(logFile));
L = L(L ~= "" & ~startsWith(L, "#") & ~startsWith(L, "t_ms") & count(L, ",") == 12);  % 13 fields only
D = str2double(split(L, ","));
D = D(~isnan(D(:,1)), :);
[~, order] = sort(D(:,1)); D = D(order, :);   % in case the log was restarted mid-way

t   = (D(:,1) - D(1,1)) / 1000;           % s
alt = D(:,2);  press = D(:,3);  temp = D(:,4);
H   = D(:,5:7);                           % ADXL375, m/s^2
A   = D(:,8:10);                          % BMI088 accel, m/s^2
Gy  = D(:,11:13);                         % BMI088 gyro, deg/s

%% ---- Timing check (Stage 3 will fix any problems here) ----
dt = diff(D(:,1));                        % ms
late = dt > 1.5*20;
fprintf('Recording: %.1f min, %d samples, mean rate %.1f Hz\n', t(end)/60, numel(t), (numel(t)-1)/t(end));
fprintf('Loop timing: median %.1f ms, worst %.0f ms, %d late samples (%.2f%%)\n\n', ...
        median(dt), max(dt), nnz(late), 100*nnz(late)/numel(dt));

%% ---- Trim the ends ----
k = t >= trimStart & t <= t(end) - trimEnd;
t = t(k); alt = alt(k); press = press(k); temp = temp(k);
H = H(k,:); A = A(k,:); Gy = Gy(k,:);

%% ---- Barometer ----
okB = ~isnan(alt);
pfit = polyfit(t(okB), alt(okB), 1);          % slow drift (temperature, weather)
altDetr = alt(okB) - polyval(pfit, t(okB));
baroSigma = std(altDetr);
fprintf('BAROMETER (BMP390)\n');
fprintf('  noise (1 std, drift removed): %.3f m\n', baroSigma);
fprintf('  drift: %+.2f m over %.1f min   (temperature changed %+.2f C)\n\n', ...
        pfit(1)*(t(end)-t(1)), (t(end)-t(1))/60, temp(end)-temp(1));

%% ---- Accelerometers ----
expected = [0 0 g];                           % flat, Z up
names = ["X" "Y" "Z"];

fprintf('BMI088 ACCELEROMETER (precise, low-g)\n');
[biasA, sigA] = accStats(A, expected, names);
haveH = any(~isnan(H(:)));
if haveH
    fprintf('ADXL375 ACCELEROMETER (high-g, coarse)\n');
    [biasH, sigH] = accStats(H, expected, names);
else
    fprintf('ADXL375: not in this log (skipped)\n\n');
    biasH = nan(1,3); sigH = nan(1,3);
end

fprintf('BMI088 GYRO\n');
for i = 1:3
    fprintf('  %s: bias %+7.3f deg/s, noise %.3f deg/s\n', names(i), mean(Gy(:,i), 'omitnan'), std(Gy(:,i), 'omitnan'));
end

%% ---- Values for the simulator ----
fprintf('\n================ PUT THESE INTO THE SIMULATOR ================\n');
fprintf('Phase 2/3 scripts use the vertical (Z) accelerometer and the barometer:\n');
fprintf('  baro.sigma = %.2f;   %% was 1.5 (guess)\n', baroSigma);
fprintf('  acc.sigma  = %.3f;   %% BMI088 Z, was 0.5 (guess)\n', sigA(3));
fprintf('  acc.bias   = %.3f;   %% BMI088 Z bias magnitude, was 0.3 (guess)\n', abs(biasA(3)));
fprintf('For the boost phase (above ~16 g, BMI088 saturates) the ADXL375 takes over:\n');
if haveH
    fprintf('  ADXL375 Z noise %.3f m/s^2, bias %+.3f m/s^2\n', sigH(3), biasH(3));
else
    fprintf('  (ADXL375 not logged yet - rerun once it is connected)\n');
end
fprintf('Note: 50 Hz logging here; the simulator runs the accelerometer at 100 Hz.\n');
fprintf('Per-sample noise at 100 Hz may be a little higher. Stage 3 measures it at 100 Hz.\n');

%% ---- Plots (saved straight to a PNG: MATLAB Online figures can hang) ----
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1100 750]);

subplot(2,2,1);
plot(t, alt, '.', 'MarkerSize', 3); hold on;
plot(t(okB), polyval(pfit, t(okB)), 'r', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Altitude (m)');
title(sprintf('Barometer: noise %.2f m (1\\sigma)', baroSigma)); legend('Samples', 'Drift');

subplot(2,2,2);
histogram(altDetr, 60, 'Normalization', 'pdf'); hold on;
x = linspace(min(altDetr), max(altDetr), 200);
plot(x, exp(-x.^2/(2*baroSigma^2)) / (baroSigma*sqrt(2*pi)), 'r', 'LineWidth', 1.5);
grid on; xlabel('Altitude error (m)'); title('Barometer noise vs Gaussian');

subplot(2,2,3);
plot(t, A(:,3) - g, '.', 'MarkerSize', 3); hold on;
plot(t, H(:,3) - g, '.', 'MarkerSize', 3);
grid on; xlabel('Time (s)'); ylabel('Z accel − g (m/s^2)');
title(sprintf('Z accel: BMI088 \\sigma = %.3f, ADXL375 \\sigma = %.3f m/s^2', sigA(3), sigH(3)));
legend('BMI088', 'ADXL375');

subplot(2,2,4);
plot(t, movmean(A(:,3) - g, 50*10, 'omitnan'), 'LineWidth', 1.5); hold on;
plot(t, movmean(alt - alt(find(okB,1)), 50*10, 'omitnan'), 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); title('10 s moving averages: slow drift');
legend('BMI088 Z − g (m/s^2)', 'Altitude change (m)');

sgtitle('Stage 2: sensor noise and bias (board flat and still)');
exportgraphics(f, 'stage2_noise.png', 'Resolution', 200);
fprintf('\nSaved stage2_noise.png\n');

%% ======================= LOCAL FUNCTIONS =======================
function [bias, sig] = accStats(M, expected, names)
    bias = zeros(1,3); sig = zeros(1,3);
    for i = 1:3
        m = mean(M(:,i), 'omitnan');
        bias(i) = m - expected(i);
        sig(i)  = std(M(:,i), 'omitnan');
        fprintf('  %s: mean %+8.4f m/s^2, bias %+7.4f m/s^2, noise %.4f m/s^2\n', names(i), m, bias(i), sig(i));
    end
    mag = mean(vecnorm(M, 2, 2), 'omitnan');
    fprintf('  |a| = %.4f m/s^2 (should be ~9.807; tilt barely changes this)\n\n', mag);
end
