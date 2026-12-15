%% Shared parameters for lfr_sim.m and simulink/lfr_model.slx (added Dec 2026)
% Not part of the original project. Robot size, motor speed and track are
% typical assumptions; PWM values, threshold and rules come from line_follower.ino.

%% Track: closed centre-line, points every ~2 mm
trk = lfr_make_track();
lineHalfW = 0.0095;                 % 19 mm wide electrical tape

%% Robot (assumed)
rb.B      = 0.14;                   % wheel track [m]
rb.vmax   = 0.70;                   % wheel speed at PWM 255 [m/s]
rb.tau    = 0.08;                   % motor time constant [s]
rb.stall  = 60;                     % below this PWM the motor stalls
rb.tstall = 0.03;                   % how fast a stalled wheel stops [s]
rb.sx     = 0.075;                  % sensor bar ahead of axle [m]
rb.pitch  = 0.012;                  % sensor spacing [m]
% sensor i (bit i, pin A(i)) lateral offset: bits 5-7 are on the LEFT
% (the sketch turns left when they see the line), so bit 0 is far right.
rb.sy     = ((0:7) - 3.5) * rb.pitch;   % +y = left of robot
rb.halfW  = lineHalfW;
rb.ir_white = 900;  rb.ir_black = 200;  rb.ir_noise = 15;   % analogRead() values
rb.threshold = 500;                 % from the sketch

%% Loop timing
% sketch: delay(50) + 8 analogRead (~0.11 ms each) + Serial.println.
% Serial.println only copies ~10 bytes into the 64-byte transmit buffer,
% which empties during delay(50), so it does not slow the loop.
Tloop_sketch = 0.052;               % [s] (~51 ms, rounded to the 2 ms physics step)
Tloop_pid    = 0.010;               % [s] PID version, no delay(50)
dt           = 0.002;               % physics step [s]

%% Start pose: middle of the bottom straight, heading along the track
[~, i0] = min(hypot(trk.x - 0, trk.y + 0.7));
pose0 = [trk.x(i0), trk.y(i0), atan2(trk.y(i0+1) - trk.y(i0), trk.x(i0+1) - trk.x(i0))];

%% For the Simulink model
trkx = trk.x;  trky = trk.y;
if ~exist('ctrl_mode', 'var'), ctrl_mode = 1; end   % 1 original, 2 fixed rules, 3 PID
if ~exist('Tctrl', 'var'), Tctrl = Tloop_sketch; end
