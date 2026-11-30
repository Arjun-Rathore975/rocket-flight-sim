%% COMPARE: my MATLAB sim vs OpenRocket
% 1) Run rocket_sim_phase1 first (it creates t, h, v in the workspace)
% 2) Then run this script. It reads OpenRocket's exported CSV and overlays both.

fname = 'or_sim2.csv';   % <- your OpenRocket export file name

if ~exist('h','var') || ~exist('v','var') || ~exist('t','var')
    error('Run rocket_sim_phase1 first so t, h and v exist in the workspace.');
end

%% ---- Read OpenRocket CSV ----
% OpenRocket writes a comment line like "# Time (s),Altitude (m),..." with the column names
L = strtrim(readlines(fname));
hdr = find(startsWith(L, "# Time"), 1);
if isempty(hdr)
    error('Could not find the "# Time ..." header line. Re-export with "Include field descriptions" ticked.');
end
names = strtrim(split(extractAfter(L(hdr), "#"), ","));

rows = L(~startsWith(L, "#") & L ~= "");
D = str2double(split(rows, ","));
D = D(all(~isnan(D(:,1:3)),2), :);

col = @(key) find(startsWith(names, key), 1);
orT = D(:, col("Time"));
orH = D(:, col("Altitude ("));
orV = D(:, col("Vertical velocity"));

% Only compare up to apogee (my sim stops there)
[orHmax, iA] = max(orH);
orT = orT(1:iA); orH = orH(1:iA); orV = orV(1:iA);

%% ---- Numbers ----
[myHmax, iMy] = max(h);
pct = @(a,b) 100*(a-b)/b;

fprintf('\n%-18s %10s %12s %8s\n', '', 'MATLAB', 'OpenRocket', 'Diff');
fprintf('%-18s %9.1f m %10.1f m %+7.1f%%\n', 'Apogee',        myHmax,  orHmax,   pct(myHmax, orHmax));
fprintf('%-18s %9.1f m/s %8.1f m/s %+6.1f%%\n', 'Max velocity', max(v), max(orV), pct(max(v), max(orV)));
fprintf('%-18s %9.2f s %10.2f s %+7.1f%%\n', 'Time to apogee', t(iMy), orT(end), pct(t(iMy), orT(end)));

%% ---- Plots ----
hasCd = ~isempty(col("Drag coefficient")) && ~isempty(col("Mach number"));
nPlots = 2 + hasCd;

figure('Name','MATLAB vs OpenRocket','Color','w','Position',[100 100 400*nPlots 400]);

subplot(1,nPlots,1);
plot(t, h, 'LineWidth', 2); hold on;
plot(orT, orH, '--', 'LineWidth', 2);
grid on; xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude');
legend(sprintf('MATLAB (%.0f m)', myHmax), sprintf('OpenRocket (%.0f m)', orHmax), 'Location','southeast');

subplot(1,nPlots,2);
plot(t, v, 'LineWidth', 2); hold on;
plot(orT, orV, '--', 'LineWidth', 2);
grid on; xlabel('Time (s)'); ylabel('Velocity (m/s)'); title('Velocity');
legend('MATLAB', 'OpenRocket');

if hasCd
    M  = D(1:iA, col("Mach number"));
    Cd = D(1:iA, col("Drag coefficient"));
    subplot(1,nPlots,3);
    plot(M, Cd, '.', 'MarkerSize', 6); grid on;
    xlabel('Mach number'); ylabel('Drag coefficient'); title('OpenRocket Cd vs Mach');
    yline(evalin('base','rocket.Cd'), 'r--', 'MATLAB fixed Cd');
end

sgtitle(sprintf('AeroTech H128W — apogee difference %+.1f%%', pct(myHmax, orHmax)));
