function [pwmL, pwmR] = lfr_controller(val, mode, Tctrl, rb)
% One pass of loop() on the Arduino (added Dec 2026). Shared by lfr_sim.m
% and the Simulink model. Call "clear lfr_controller" before a new run.
%   mode 1 = original line_follower.ino, exactly as written
%   mode 2 = fixed rules (see README)
%   mode 3 = PID on the weighted line position
% Positive PWM = wheel forward; negative = IN1/IN2 reversed.
    persistent ePrev lastSeen lastTurn
    if isempty(ePrev), ePrev = 0; lastSeen = 0; lastTurn = 1; end
    onLine  = val < rb.threshold;             % same threshold as the sketch
    pattern = sum(onLine .* 2.^(0:7));
    pwmL = 0; pwmR = 0;
    if mode == 1
        if pattern == 24                          % B00011000
            pwmL = 150;  pwmR = 150;              % forward()
        elseif bitand(pattern, 224)               % B11100000
            pwmL = -120; pwmR = 120;              % turnLeft(): pivot
        elseif bitand(pattern, 7)                 % B00000111
            pwmL = 120;  pwmR = -120;             % turnRight(): pivot
        else
            pwmL = 0;    pwmR = 0;                % stopMotors()
        end
    elseif mode == 2
        if bitand(pattern, 192)                   % B11000000 far left: pivot left
            pwmL = -120; pwmR = 120; lastTurn = 1;
        elseif bitand(pattern, 3)                 % B00000011 far right: pivot right
            pwmL = 120;  pwmR = -120; lastTurn = -1;
        elseif bitand(pattern, 32)                % B00100000 slightly left: gentle turn
            pwmL = 80;   pwmR = 150;  lastTurn = 1;
        elseif bitand(pattern, 4)                 % B00000100 slightly right: gentle turn
            pwmL = 150;  pwmR = 80;   lastTurn = -1;
        elseif bitand(pattern, 24)                % either centre sensor: forward
            pwmL = 150;  pwmR = 150;
        else                                      % lost: keep turning to the last side
            pwmL = -120*lastTurn; pwmR = 120*lastTurn;
        end
    else
        Kp = 40; Kd = 1.2; base = 150;
        w = max(0, rb.ir_white - val);            % darkness weight per sensor
        if sum(w) > 150
            e = sum(w .* rb.sy)/sum(w) / rb.pitch;   % line position, sensor units (+ = left)
            lastSeen = sign(e);
        else
            e = 4.5*lastSeen;                     % lost: keep turning toward last side
        end
        u = Kp*e + Kd*(e - ePrev)/Tctrl;
        ePrev = e;
        pwmL = max(-255, min(255, base - u));
        pwmR = max(-255, min(255, base + u));
    end
end
