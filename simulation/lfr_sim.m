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
%           ~60 ms loop: delay(50) plus reads and Serial printing).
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

%% 1. Track: closed centre-line, points every ~2 mm
trk = make_track();
lineHalfW = 0.0095;                 % 19 mm wide electrical tape

%% 2. Robot (assumed)
rb.B      = 0.14;                   % wheel track [m]
rb.vmax   = 0.70;                   % wheel speed at PWM 255 [m/s]
rb.tau    = 0.08;                   % motor time constant [s]
rb.sx     = 0.075;                  % sensor bar ahead of axle [m]
rb.pitch  = 0.012;                  % sensor spacing [m]
% sensor i (bit i, pin A(i)) lateral offset: bits 5-7 are on the LEFT
% (the sketch turns left when they see the line), so bit 0 is far right.
rb.sy     = ((0:7) - 3.5) * rb.pitch;   % +y = left of robot

%% 3. Run both controllers
Tsim = 40;
resA = run_robot('original', trk, rb, lineHalfW, Tsim);
resF = run_robot('fixed',    trk, rb, lineHalfW, Tsim);
resB = run_robot('pid',      trk, rb, lineHalfW, Tsim);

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
function trk = make_track()
% Rounded-rectangle loop with an S-bend on the top straight.
    s = linspace(0, 2*pi, 4000)'; s(end) = [];
    n = 4;  a = 1.10;  b = 0.70;
    x = a * sign(cos(s)).*abs(cos(s)).^(2/n);
    y = b * sign(sin(s)).*abs(sin(s)).^(2/n);
    top = y > 0.5 & abs(x) < 0.6;
    y(top) = y(top) - 0.12*sin(pi*(x(top) + 0.6)/0.6).^1 .* cos(pi*x(top)/1.2).^2;
    % resample evenly
    d = [0; cumsum(hypot(diff(x), diff(y)))];
    L = d(end) + hypot(x(1)-x(end), y(1)-y(end));
    si = (0:0.002:L-0.002)';
    xx = interp1([d; L], [x; x(1)], si);  yy = interp1([d; L], [y; y(1)], si);
    trk.x = xx; trk.y = yy; trk.s = si; trk.L = L;
end

function res = run_robot(mode, trk, rb, halfW, Tsim)
    dt = 0.002;  N = round(Tsim/dt);
    % start on the line, at the middle of the bottom straight, heading +x
    [~, i0] = min(hypot(trk.x - 0, trk.y + 0.7));
    x = trk.x(i0); y = trk.y(i0);
    th = atan2(trk.y(i0+1) - trk.y(i0), trk.x(i0+1) - trk.x(i0));
    vl = 0; vr = 0; pwmL = 0; pwmR = 0;
    % sketch loop: delay(50) + 8 analogRead (~0.9 ms) + Serial.println at
    % 9600 baud (up to 10 characters ~ 10 ms) -> about 60 ms per loop
    Tctrl = 0.060;  if strcmp(mode, 'pid'), Tctrl = 0.010; end
    nCtrl = round(Tctrl/dt);
    Kp = 40; Kd = 1.2; Ki = 0; base = 150; ePrev = 0; eInt = 0; lastSeen = 0; lastTurn = 1;
    nLog = 10; M = floor(N/nLog);
    res.t = zeros(M,1); res.x = res.t; res.y = res.t; res.err = res.t; res.v = res.t;
    progress = 0; lastIdx = i0; stopped = 0; m = 0;
    for k = 1:N
        if mod(k-1, nCtrl) == 0
            % --- read the 8 IR sensors (analogRead-like, line = low) ---
            sxw = x + rb.sx*cos(th) - rb.sy*sin(th);
            syw = y + rb.sx*sin(th) + rb.sy*cos(th);
            val = zeros(1,8);
            for i = 1:8
                dmin = min(hypot(trk.x - sxw(i), trk.y - syw(i)));
                cover = min(1, max(0, (halfW + 0.003 - dmin)/0.006));   % partial cover at the edge
                val(i) = 900 - 700*cover + 15*randn;
            end
            onLine = val < 500;                       % same threshold as the sketch
            if strcmp(mode, 'fixed')
                pattern = sum(onLine .* 2.^(0:7));
                if bitand(pattern, bin2dec('11000000'))
                    pwmL = -120; pwmR = 120; lastTurn = 1;   % far left: pivot left
                elseif bitand(pattern, bin2dec('00000011'))
                    pwmL = 120;  pwmR = -120; lastTurn = -1; % far right: pivot right
                elseif bitand(pattern, bin2dec('00100000'))
                    pwmL = 80;   pwmR = 150;  lastTurn = 1;  % slightly left: gentle turn
                elseif bitand(pattern, bin2dec('00000100'))
                    pwmL = 150;  pwmR = 80;   lastTurn = -1; % slightly right: gentle turn
                elseif bitand(pattern, bin2dec('00011000'))
                    pwmL = 150;  pwmR = 150;                % either centre sensor: forward
                else
                    pwmL = -120*lastTurn; pwmR = 120*lastTurn;  % lost: keep turning to last side
                end
            elseif strcmp(mode, 'original')
                pattern = sum(onLine .* 2.^(0:7));
                if pattern == bin2dec('00011000')
                    pwmL = 150;  pwmR = 150;            % forward()
                elseif bitand(pattern, bin2dec('11100000'))
                    pwmL = -120; pwmR = 120;            % turnLeft(): pivot
                elseif bitand(pattern, bin2dec('00000111'))
                    pwmL = 120;  pwmR = -120;           % turnRight(): pivot
                else
                    pwmL = 0;    pwmR = 0;              % stopMotors()
                end
            else
                w = max(0, 900 - val);                  % darkness weight per sensor
                if sum(w) > 150
                    e = sum(w .* rb.sy)/sum(w) / rb.pitch;   % line position, sensor units (+ = left)
                    lastSeen = sign(e);
                else
                    e = 4.5*lastSeen;                   % lost: keep turning toward last side
                end
                eInt = eInt + e*Tctrl;
                u = Kp*e + Kd*(e - ePrev)/Tctrl + Ki*eInt;
                ePrev = e;
                pwmL = max(-255, min(255, base - u));
                pwmR = max(-255, min(255, base + u));
            end
        end
        % --- motors (first-order lag) and differential-drive kinematics ---
        vl = vl + dt/rb.tau * (rb.vmax*pwmL/255 - vl);
        vr = vr + dt/rb.tau * (rb.vmax*pwmR/255 - vr);
        if abs(pwmL) < 60, vl = vl * (1 - dt/0.03); end   % below ~60 PWM the motor stalls
        if abs(pwmR) < 60, vr = vr * (1 - dt/0.03); end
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
