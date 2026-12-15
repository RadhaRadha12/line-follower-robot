%% Build lfr_model.slx programmatically (added Dec 2026)
% Line follower: 8-sensor IR bar on A0-A7 -> Arduino loop() from
% line_follower.ino -> L298N + two DC motors -> differential drive on the track.
% The sensor and controller code is shared with lfr_sim.m (lfr_sensors.m,
% lfr_controller.m). ctrl_mode (1 original, 2 fixed rules, 3 PID) and
% Tctrl (loop time) are read from the base workspace. Run once, then run_lfr_model.
mdl  = 'lfr_model';
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fullfile(here, [mdl '.slx']), 'file'), delete(fullfile(here, [mdl '.slx'])); end
new_system(mdl);  open_system(mdl);
set_param(mdl, 'PreLoadFcn', 'addpath(fullfile(fileparts(get_param(bdroot,''FileName'')), ''..'')); lfr_params;', ...
    'StopTime', '40', 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', 'dt', 'ReturnWorkspaceOutputs', 'on');
evalin('base', 'lfr_params');

%% --- Robot body: differential drive ---
add_mfb(mdl, 'Differential drive', [ ...
'function [xd, yd, thd, v, om] = diffdrive(vl, vr, th, rb)' newline ...
'% v = (vL + vR)/2, omega = (vR - vL)/B' newline ...
'v = (vl + vr)/2;  om = (vr - vl)/rb.B;' newline ...
'xd = v*cos(th);  yd = v*sin(th);  thd = om;' newline], [520 100 660 240], {'rb'});
st = {'x', 'pose0(1)'; 'y', 'pose0(2)'; 'theta', 'pose0(3)'};
for k = 1:3
    add_block('simulink/Continuous/Integrator', [mdl '/' st{k,1}], 'InitialCondition', st{k,2}, ...
        'Position', [720 95+45*(k-1) 750 125+45*(k-1)]);
    add_line(mdl, sprintf('Differential drive/%d', k), [st{k,1} '/1']);
end
add_line(mdl, 'theta/1', 'Differential drive/3', 'autorouting', 'smart');
add_block('simulink/Signal Routing/Mux', [mdl '/Pose'], 'Inputs', '3', 'Position', [810 95 815 215]);
for k = 1:3, add_line(mdl, [st{k,1} '/1'], sprintf('Pose/%d', k)); end

%% --- Arduino: sensors read once per loop() ---
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/loop() period'], 'SampleTime', 'Tctrl', ...
    'Position', [860 140 900 170]);
add_line(mdl, 'Pose/1', 'loop() period/1');
add_mfb(mdl, 'IR sensor bar A0-A7', [ ...
'function val = irbar(pose, trkx, trky, rb)' newline ...
'% 8 IR sensors read with analogRead(): line = low. Code in lfr_sensors.m.' newline ...
'val = lfr_sensors(pose, trkx, trky, rb);' newline], [950 120 1090 190], {'trkx', 'trky', 'rb'});
add_line(mdl, 'loop() period/1', 'IR sensor bar A0-A7/1');
add_mfb(mdl, 'Arduino loop()', [ ...
'function [pwmL, pwmR] = ardloop(val, ctrl_mode, Tctrl, rb)' newline ...
'% Steering rules of line_follower.ino (ctrl_mode 1), the fixed rules (2)' newline ...
'% or PID (3). Code in lfr_controller.m, shared with lfr_sim.m.' newline ...
'[pwmL, pwmR] = lfr_controller(val, ctrl_mode, Tctrl, rb);' newline], [1140 120 1290 190], {'ctrl_mode', 'Tctrl', 'rb'});
add_line(mdl, 'IR sensor bar A0-A7/1', 'Arduino loop()/1');

%% --- L298N + motors: lag, stall below ~60 PWM ---
mot = @(fn) [ ...
'function dv = ' fn '(pwm, v, rb)' newline ...
'% Wheel speed follows vmax*PWM/255 with lag tau; below the stall PWM the' newline ...
'% motor cannot turn and the wheel stops quickly.' newline ...
'dv = (rb.vmax*pwm/255 - v)/rb.tau - (abs(pwm) < rb.stall)*v/rb.tstall;' newline];
mn = {'L298N + left motor', 'vL', 'left_motor'; 'L298N + right motor', 'vR', 'right_motor'};
for k = 1:2
    add_mfb(mdl, mn{k,1}, mot(mn{k,3}), [200 60+150*(k-1) 330 120+150*(k-1)], {'rb'});
    add_block('simulink/Continuous/Integrator', [mdl '/' mn{k,2}], 'Position', [390 75+150*(k-1) 420 105+150*(k-1)]);
    add_line(mdl, [mn{k,1} '/1'], [mn{k,2} '/1']);
    add_line(mdl, [mn{k,2} '/1'], [mn{k,1} '/2'], 'autorouting', 'smart');
    add_line(mdl, sprintf('Arduino loop()/%d', k), [mn{k,1} '/1'], 'autorouting', 'smart');
    add_line(mdl, [mn{k,2} '/1'], sprintf('Differential drive/%d', k), 'autorouting', 'smart');
end

%% --- Logging ---
sigs = {'x','x/1'; 'y','y/1'; 'v','Differential drive/4'; 'om','Differential drive/5'; ...
        'pwmL','Arduino loop()/1'; 'pwmR','Arduino loop()/2'; 'ir','IR sensor bar A0-A7/1'};
for k = 1:size(sigs,1)
    b = [mdl '/log_' sigs{k,1}];
    add_block('simulink/Sinks/To Workspace', b, 'VariableName', sigs{k,1}, 'SaveFormat', 'Timeseries', ...
        'Position', [1400 20+55*k 1460 40+55*k]);
    add_line(mdl, sigs{k,2}, ['log_' sigs{k,1} '/1'], 'autorouting', 'smart');
end
a = Simulink.Annotation([mdl '/Line follower robot: IR bar, Arduino loop(), L298N motors, differential drive (added Dec 2026, not part of the original project)']);
a.Position = [30 480 800 500];
save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Saved %s\n', fullfile(here, [mdl '.slx']));

function add_mfb(mdl, name, code, pos, params)
    blk = [mdl '/' name];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
    ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script = code;
    for k = 1:numel(params)
        d = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
        d.Scope = 'Parameter';
    end
end
