%% Line follower robot: track, IR sensor array and controller simulation (added Dec 2026)
% -------------------------------------------------------------------------
% Simulation written in December 2026 as a follow-up to the Arduino
% project. It is NOT part of the original project files.
%
% What it does
%   1. Builds a closed test track (black line on white) with straights,
%      corners and an S-bend.
%   2. Models the robot: two-wheel differential drive, motors that respond
%      to PWM with a time lag, and an 8-sensor IR array in front of the axle.
%      Each sensor gives an analogRead()-style value (dark line = low).
%   3. Runs two controllers on the same robot and track:
%        a) "Original":  the rules in line_follower.ino, exactly as written
%           (8-bit pattern, forward / pivot left / pivot right / stop,
%           ~51 ms loop: delay(50) plus 8 analogReads).
%        b) "Fixed rules": the same rule-based idea with small changes:
%           forward if EITHER centre sensor sees the line, gentle turns for
%           the next sensors out, pivots only for the outer sensors, and
%           keep turning to the last side instead of stopping when lost.
%        c) "PID": weighted line position from the same 8 sensors with a
%           PID steering correction, a common upgrade.
%
% Robot size, motor speed and track shape are typical assumptions.
%
% Run:  lfr_sim      (plots are also saved to ./results)
% -------------------------------------------------------------------------
if ~exist('SHOW_FIGS', 'var'), SHOW_FIGS = true; end
clearvars -except SHOW_FIGS
here   = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% 1-2. Track, robot and timing (shared with the Simulink model)
lfr_params;

%% 3. Run the three controllers
Tsim = 40;
rng(5);
resA = run_robot(1, trk, rb, pose0, Tloop_sketch, dt, Tsim);
resF = run_robot(2, trk, rb, pose0, Tloop_sketch, dt, Tsim);
resB = run_robot(3, trk, rb, pose0, Tloop_pid,    dt, Tsim);

fprintf('\n--- Line follower simulation results (%.0f s run) ---\n', Tsim);
report('Original sketch', resA, trk);
report('Fixed rules',     resF, trk);
report('PID upgrade',     resB, trk);

%% 4. Plots
vis = 'on'; if ~SHOW_FIGS, vis = 'off'; end
f1 = figure('Color','w','Visible',vis,'Position',[100 100 1350 450]); set_light(f1);
tiledlayout(f1, 1, 3, 'TileSpacing','compact');
allRes = {resA, resF, resB};  ttls = {'Original sketch', 'Fixed rules', 'PID'};
for c = 1:3
    nexttile; res = allRes{c}; ttl = ttls{c};
    plot(trk.x, trk.y, 'k', 'LineWidth', 4); hold on; axis equal; grid on;
    plot(res.x, res.y, 'Color', [0 0.45 0.74], 'LineWidth', 1.4);
    plot(res.x(1), res.y(1), 'go', 'MarkerFaceColor', 'g');
    plot(res.x(end), res.y(end), 'rs', 'MarkerFaceColor', 'r');
    title(sprintf('%s: %.1f laps, stopped %.0f%% of the time', ttl, res.laps, 100*res.stopFrac));
    xlabel('x (m)'); ylabel('y (m)');
end
exportgraphics(f1, fullfile(outDir, 'lfr_paths.png'), 'Resolution', 150);

f2 = figure('Color','w','Visible',vis,'Position',[150 150 900 420]); set_light(f2);
tiledlayout(f2, 2, 1, 'TileSpacing','compact');
nexttile; plot(resA.t, 1000*resA.err, resF.t, 1000*resF.err, resB.t, 1000*resB.err, 'LineWidth', 1.1);
ylabel('Lateral error (mm)'); legend('Original', 'Fixed rules', 'PID'); grid on;
title('Distance of the robot centre from the line');
nexttile; plot(resA.t, resA.v, resF.t, resF.v, resB.t, resB.v, 'LineWidth', 1.1);
ylabel('Forward speed (m/s)'); xlabel('Time (s)'); grid on;
exportgraphics(f2, fullfile(outDir, 'lfr_error_speed.png'), 'Resolution', 150);

%% ---------------------------------------------------------------------
function res = run_robot(mode, trk, rb, pose0, Tctrl, dt, Tsim)
    clear lfr_controller                       % reset the controller's memory
    N = round(Tsim/dt);  nCtrl = round(Tctrl/dt);
    x = pose0(1); y = pose0(2); th = pose0(3);
    vl = 0; vr = 0; pwmL = 0; pwmR = 0;
    nLog = 10; M = floor(N/nLog);
    res.t = zeros(M,1); res.x = res.t; res.y = res.t; res.err = res.t; res.v = res.t;
    [~, lastIdx] = min(hypot(trk.x - x, trk.y - y));
    progress = 0; stopped = 0; m = 0;
    for k = 1:N
        if mod(k-1, nCtrl) == 0
            val = lfr_sensors([x y th], trk.x, trk.y, rb);      % read the 8 IR sensors
            [pwmL, pwmR] = lfr_controller(val, mode, Tctrl, rb); % one pass of loop()
        end
        % --- motors (first-order lag, stall below ~60 PWM) and differential drive ---
        vl = vl + dt*((rb.vmax*pwmL/255 - vl)/rb.tau - (abs(pwmL) < rb.stall)*vl/rb.tstall);
        vr = vr + dt*((rb.vmax*pwmR/255 - vr)/rb.tau - (abs(pwmR) < rb.stall)*vr/rb.tstall);
        v  = (vl + vr)/2;  om = (vr - vl)/rb.B;
        x  = x + v*cos(th)*dt;  y = y + v*sin(th)*dt;  th = th + om*dt;
        % progress along the track (search near the last index)
        idx = mod(lastIdx - 1 + (-50:50), numel(trk.x)) + 1;
        [dmin, j] = min(hypot(trk.x(idx) - x, trk.y(idx) - y));
        newIdx = idx(j);
        step = newIdx - lastIdx;
        if step < -numel(trk.x)/2, step = step + numel(trk.x); end
        if step >  numel(trk.x)/2, step = step - numel(trk.x); end
        progress = progress + step;  lastIdx = newIdx;
        if abs(v) < 0.01 && abs(om) < 0.05, stopped = stopped + dt; end
        if mod(k, nLog) == 0
            m = m + 1; res.t(m) = k*dt; res.x(m) = x; res.y(m) = y; res.err(m) = dmin; res.v(m) = v;
        end
    end
    res.laps = progress*0.002 / trk.L;
    res.stopFrac = stopped / Tsim;
end

function report(name, res, trk)
    moving = res.v > 0.02;
    fprintf('%-16s: %.2f laps (%.1f m), stopped %.0f%% of the time, RMS error %.1f mm, mean speed when moving %.2f m/s\n', ...
        name, res.laps, res.laps*trk.L, 100*res.stopFrac, 1000*sqrt(mean(res.err.^2)), mean(res.v(moving)));
end

function set_light(f)
% Force a light figure theme (MATLAB R2025a+ may default to dark mode).
    try, theme(f, 'light'); catch, end
end
