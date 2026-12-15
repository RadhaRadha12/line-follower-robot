%% Run lfr_model.slx with all three controllers, save plots and a model picture (added Dec 2026)
here = fileparts(mfilename('fullpath'));  cd(here);  addpath(fullfile(here, '..'));
mdl = 'lfr_model';
if ~exist(fullfile(here, [mdl '.slx']), 'file'), build_lfr_model; end
lfr_params;
load_system(mdl);
outDir = fullfile(here, 'results');  if ~exist(outDir, 'dir'), mkdir(outDir); end
names = {'Original sketch', 'Fixed rules', 'PID'};  Ts = [Tloop_sketch Tloop_sketch Tloop_pid];
f = figure('Color','w','Position',[100 100 1350 450]);  try, theme(f,'light'); catch, end
tiledlayout(f, 1, 3, 'TileSpacing','compact');
fprintf('\n--- Simulink line follower model (40 s run) ---\n');
for c = 1:3
    assignin('base', 'ctrl_mode', c);  assignin('base', 'Tctrl', Ts(c));
    rng(5);
    out = sim(mdl);
    t = out.x.Time;  x = squeeze(out.x.Data);  y = squeeze(out.y.Data);
    v = squeeze(out.v.Data);  om = squeeze(out.om.Data);
    % progress along the track and distance from the line
    [~, last] = min(hypot(trk.x - x(1), trk.y - y(1)));  prog = 0;  err = zeros(size(x));  n = numel(trk.x);
    for k = 1:numel(x)
        idx = mod(last - 1 + (-50:50), n) + 1;
        [err(k), j] = min(hypot(trk.x(idx) - x(k), trk.y(idx) - y(k)));
        stp = idx(j) - last;  stp = stp - n*(stp > n/2) + n*(stp < -n/2);
        prog = prog + stp;  last = idx(j);
    end
    laps = prog*0.002/trk.L;
    stopped = mean(abs(v) < 0.01 & abs(om) < 0.05);
    fprintf('%-16s: %.2f laps (%.1f m), stopped %.0f%% of the time, RMS error %.1f mm\n', ...
        names{c}, laps, laps*trk.L, 100*stopped, 1000*sqrt(mean(err.^2)));
    nexttile; plot(trk.x, trk.y, 'k', 'LineWidth', 4); hold on; axis equal; grid on;
    plot(x, y, 'Color', [0 0.45 0.74], 'LineWidth', 1.4);
    plot(x(1), y(1), 'go', 'MarkerFaceColor', 'g');  plot(x(end), y(end), 'rs', 'MarkerFaceColor', 'r');
    title(sprintf('Simulink, %s: %.1f laps', names{c}, laps));  xlabel('x (m)'); ylabel('y (m)');
end
assignin('base', 'ctrl_mode', 1);  assignin('base', 'Tctrl', Tloop_sketch);
exportgraphics(f, fullfile(outDir, 'lfr_simulink_paths.png'), 'Resolution', 150);
print(['-s' mdl], '-dpng', '-r150', fullfile(outDir, 'lfr_simulink_model.png'));
